#include <Arduino.h>
#include "esp_sleep.h"
#include "esp_system.h"  // esp_reset_reason()，区分真正上电与深睡唤醒
#include "driver/gpio.h"  // for access to gpio_num_t / GPIO_NUM_6
#include "driver/rtc_io.h" // 深睡期间保持 modePin 下拉，见 configureWakeSources()
#include <SPI.h>
#include <SD.h>
#include <FFat.h>
#include <Wire.h>
#include <DHTesp.h>
#include <SparkFun_AS7343.h>
#include <time.h>
#include "display_gateway.h"
#include "tasks.h"

// ====================== CONSTANTS & PINS ======================
// ★ 2026-11-09：一分钟一轮，一小时一条。睡眠时长【反算】，不再写死。
//
// 【为什么不再写死睡眠时长】原来是「醒 20s + 睡 10s」，然后按 30s 一轮推出
// 「一小时 = 120 轮」。但实测一轮是 36.6s —— 采样工作（导轨稳定 1.5s +
// DHT11 约 2.5s + AS7343 积分 + 落盘前 delay(2000)）比等待窗口多出约 6.6s，
// 而那个推导假设「醒着的时间 == 等待窗口」。
// 结果「每小时一条」实际是每 73 分钟一条，偏 22%，注释却写着一小时。
//
// 现在反过来：先定一轮多长，睡前用
//     睡眠 = 周期 - 这一轮已经醒了多久(millis())
// 算出来（millis() 在深睡唤醒后从 0 重新开始，所以它就是本轮醒着的时长）。
// 采样快慢不再影响周期，上面那个偏差从根上消失。
const uint32_t CYCLE_PERIOD_MS = 60UL * 1000UL;    // 一轮（醒+睡）= 1 分钟
// ★ 2026-12-04：等待窗口分两档。
//
// 这 20 秒的用途是【人刚插上板子时来得及接串口】—— 而那只在冷启动
// （插电 / 按复位）时需要，深睡自动唤醒时没人在等着连串口。
// 实测代价：醒 26.5s / 周期 60s = 占空比 44%，其中 20 秒纯空转（闪 LED +
// delay(500)），而导轨全程开着。改成 3s 之后占空比降到约 16%，
// 按同电压区间的实测放电速率（44% → 17.2 mV/h，73% → 33.4 mV/h，
// 基本成正比）预计还能再降一半。
const uint32_t AWAKE_WINDOW_COLD_MS  = 20 * 1000;  // 冷启动：留足接串口的时间
const uint32_t AWAKE_WINDOW_WAKE_MS  = 3 * 1000;   // 深睡唤醒：无人值守，够采样就行
uint32_t awakeWindowMs() {
  return (esp_reset_reason() != ESP_RST_DEEPSLEEP) ? AWAKE_WINDOW_COLD_MS
                                                  : AWAKE_WINDOW_WAKE_MS;
}
const uint32_t MIN_SLEEP_MS = 1000;                // 醒着超出周期时的兜底睡眠
const uint32_t MODE_SWITCH_DELAY_MS = 5000;         // modePin(GPIO12) must stay LOW for 5s before leaving display mode
// 落盘间隔。注意【不再按轮数判断】—— 改成累计真实经过的毫秒数，
// 理由见下面 msSinceRecord 的注释。
const uint32_t RECORD_INTERVAL_MS = 60UL * 60UL * 1000UL;   // 一小时
// ★ 2026-12-04：低电压时改成每轮都落盘。
//
// 【依据】2026-11-15~19 那次 101 小时实测的分段放电速率：
//     5500-5000mV  20h   21.1 mV/h      ← 平台
//     5000-4500mV  28h   16.9 mV/h
//     4500-4000mV  23h   21.0 mV/h
//     4000-3500mV  15h   28.8 mV/h
//     3500-3000mV   3h  142.7 mV/h      ← 崖
//     3000-2300mV   3h  164.7 mV/h
// 崖从 3.5V 到 2.37V 只用 6 小时 —— 按一小时一条，整个崖只落 6 个点。
// 低于下面这个阈值就每轮都落，把末段拍清楚。
const int RECORD_DENSE_BELOW_MV = 4000;

// 本轮该睡多久。awakeMs 传 millis()。
uint32_t plannedSleepMs(uint32_t awakeMs) {
  if (awakeMs + MIN_SLEEP_MS >= CYCLE_PERIOD_MS) {
    return MIN_SLEEP_MS;   // 采样异常拖长，别算出负数或 0
  }
  return CYCLE_PERIOD_MS - awakeMs;
}
const int STORAGE_MODE = 0;                         // 0 = SD card, 1 = FFat flash
int led = LED_BUILTIN;
// ★ 2026-10-30：从 GPIO5 换到 GPIO12。
// GPIO5 在本板上是 J5 三脚传感器的信号脚（DHT11 插这儿），和模式选择【撞脚】——
// DHT11 模块的上拉让 GPIO5 恒为 HIGH，于是固件永远进 display 模式、永远进不了 logger。
// GPIO12 是 J8 六脚排针的第 1 脚，本板上空着。
// 选它还有一个硬约束：configureWakeSources() 用 modePin 做 EXT0 深睡唤醒源，
// 而 EXT0 要求 RTC GPIO —— ESP32-S3 的 RTC GPIO 只有 GPIO0~21。
// J8 那六个脚（GPIO12~17）都在范围内，GPIO35 那类就不行。
const gpio_num_t modePin = GPIO_NUM_12;             // LOW = logger mode, HIGH = display mode

// ★ 2026-12-04：TMP117 的 /ALERT，过热停机的唤醒源。
//
// 【电平语义】ALERT 是开漏输出（数据表：'This open-drain output requires a
// pullup resistor'），板上 R24 4.7k 就是那颗上拉：
//     热（HIGH_Alert 置位）→ TMP117 拉低 → GPIO1 = 0
//     降到 TLow 以下       → TMP117 释放 → GPIO1 = 1
//
// 【千万不要开片内下拉】modePin 因为物理悬空需要 rtc_gpio_pulldown_en()，
// 这个脚恰恰相反 —— 片内下拉会和 R24 形成一条常通分压支路，持续漏几十 µA。
// 对一个 starved power 节点，这和那条 300µA 的电池分压是同量级的问题。
// 外部上拉的好处是深睡期间电平天然保持，不需要 rtc_gpio_hold 那套
// （esp_sleep.h: 'Internal pullups and pulldowns don't work when RTC
//  peripherals are shut down. In this case, external resistors need to be added.'）。
const gpio_num_t alertPin = GPIO_NUM_1;

// ---- 固态继电器 ASSR-1218：拉高才给对应那一路传感器供电 ----
// 来源 StarvedLogger_PCB.kicad_pcb，完整表见 hardware/PINOUT.md。
// 【为什么必须显式管】不拉高时传感器【完全没电】，而没电的 I2C/单总线
// 初始化仍可能逐步"返回成功"（库只检查通信错误，不回读验证），
// 症状只剩「读数恒 0 且不随环境变化」—— 和传感器损坏完全同构。
const int ssr3v3SensorPin  = 33;   // U6 -> /3.3v Sensor   -> J6 四脚 3.3V I2C
const int ssr3v3Sensor1Pin = 47;   // U5 -> /3.3v Sensor_1 -> J5 三脚 3.3V 单总线（DHT11）
const int ssr6vSensorPin   = 26;   // U4 -> /6v Sensor     -> J7 三脚 6V
const int ssr6vSensor1Pin  = 18;   // U7 -> /6v Sensor_1   -> J4 四脚 5V I2C
// ★ 2026-10-30：500 → 1500。DHT11 上电后要 1~2s 才响应，500ms 不够。
// 【依据】台面探针从 SSR 合闸到开读间隔约 6.7s，读得出 24.5C/30%RH；
// 项目原来只隔约 0.6s（[RAIL] ON 到 [DHT11] Reading... 的实测时间差），读不出。
// 注意瓶颈在「上电到首读」，不在「两次读之间」—— 在后者加重试和延时实测完全无效。
// 另注：DHTesp::getTempAndHumidity() 里那句 "Try a second time to read" 是【死代码】——
// 它在超时后立刻再调 readSensor()，而那个函数开头有 999ms 的 1Hz 节流闸，
// 第二次必定原地返回，一次都没真试过。所以别指望库自己的重试。
const uint32_t SENSOR_RAIL_SETTLE_MS = 1500;  // 合闸后等轨电压建立 + 传感器上电复位

void enableSensorRails(bool on) {
  const int pins[] = {ssr3v3SensorPin, ssr3v3Sensor1Pin,
                      ssr6vSensorPin, ssr6vSensor1Pin};
  for (int pin : pins) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, on ? HIGH : LOW);
  }
  Serial.printf("[RAIL] sensor rails %s (GPIO %d/%d/%d/%d)\n",
                on ? "ON" : "OFF", ssr3v3SensorPin, ssr3v3Sensor1Pin,
                ssr6vSensorPin, ssr6vSensor1Pin);
}

// ⚠️ 本板上这三个脚不是电源开关，【不要再用】。保留仅为标注冲突：
//   T10 = GPIO10 -> /I2C_SDA 5v      T6 = GPIO6 -> 未连接
//   T9  = GPIO9  -> /I2C_SCL 3.3V
// 外设供电请用 enableSensorRails()。
const int switch1Pin = T10;    // = GPIO10，实为 I2C SDA 5V —— 勿驱动
const int switch2Pin = T6;     // = GPIO6，本板未连接
const int switch3Pin = T9;     // = GPIO9，实为 I2C SCL 3.3V —— 勿驱动
// ★ 2026-12-16：T13 → GPIO3。原来是错的，而且【指示灯从来没亮过】。
//
// variant 头文件里 `static const uint8_t T13 = 13;`，所以 batteryLedPin 一直是
// GPIO13 —— 而 GPIO13 在本板上是 J8 第2脚，【悬空排针】。
// 板上真正的指示灯在 /LOW_BAT_LED = GPIO3（R12 1k → D1），见 hardware/PINOUT.md。
// 固件一直在驱动一个没接任何东西的排针脚，digitalWrite 不报错，所以没人发现 ——
// 和 10-30 那批 Feather-vs-PCB 引脚错配同一类，当时漏掉了这一个。
//
// GPIO3 是 ESP32-S3 的 strapping 脚（JTAG_SEL），但 strapping 只在复位那一刻
// 采样，开机后当普通输出驱动没问题。
const int batteryLedPin = 3;

// ★ 2026-12-16：给 modePin 当高电平源。
//
// modePin(GPIO12 = J8 第1脚) 物理悬空，要进 display 模式得把它拉高，而
// 【J8 六个脚全是纯 GPIO、没有 VCC 脚】，本来只能从 J1 的 +3.3V 飞线。
// 把相邻的 J8 第2脚(GPIO13)配成高电平输出之后，一个 2.54mm 跳线帽短接
// J8 的 1-2 脚就能进 display 模式。
//
// 【不在深睡期间 hold 住】插着跳线帽时 3.3V 会经 GPIO12 的片内下拉持续漏电
// （按片内拉阻 45k 估算约 73µA，这个阻值未查证），而不 hold 的话深睡期间
// 它是高阻、跳线帽插错也驱动不了东西。代价是插上后最多等一个周期（60s）
// 才切过去 —— 每次唤醒 setup 都会重新拉高、然后才读 modePin，所以功能不受影响。
//
// ⚠️ J8 第3脚是 GPIO14 = VH400 的土壤信号线。跳线帽插偏一位（2-3 脚）
// 就是把推挽输出怼到 VH400 的运放输出上（源阻抗实测几百欧，约 5.8mA）。
const gpio_num_t modeSrcPin = GPIO_NUM_13;


// ★ 2026-10-30：A3(GPIO15) → GPIO5。本板 J5 三脚 3.3V 传感器的信号脚经 R5 1k 接 GPIO5。
// 原来的 A3 是 Adafruit Feather variant 的别名，在本板上是 J8 的空脚。
// 供电走 U5 固态继电器（GPIO47），不拉高没电。
const int sensor1Pin = 5;    // DHT11 data pin -> J5 Pin_3
// ★ 2026-11-09：土壤湿度（Vegetronix VH400）启用。引脚值没变，但含义完全变了。
//
// 【为什么不是 J7】J7 是本板唯一的三脚模拟插座，但它的信号脚经 R4 1k 接 GPIO21，
// 而 ESP32-S3 的 ADC 只覆盖 GPIO1~10(ADC1) 和 GPIO11~20(ADC2) ——
// 【GPIO21 不是 ADC 脚】。analogRead(21) 不报错，返回垃圾。
// 依据：soc/esp32s3/include/soc/adc_channel.h，ADC2_GPIO20_CHANNEL 是最后一个。
//
// 【现在怎么接】VH400 三根线拆成两个插座：
//     红线(POWER) → J7 第1脚  /6v Sensor（SSR U4 / GPIO26 控制，不拉高没电）
//     裸线(GND)   → J7 第2脚  GND         ← J8 整排都是纯 GPIO，没有 GND 脚，所以必须留在 J7
//     黑线(OUT)   → J8 第3脚  GPIO14      ← 2026-11-09 实接
// J7 第3脚（→R4→GPIO21）从此空置。
//
// 【为什么 6V 供电是安全的】VH400 供电范围 3.5~20VDC，输出固定 0~3V 不随供电摆动，
// 所以不需要分压。这跟廉价电阻式模块（输出跟着 VCC 走）完全不同，别混。
// 规格来源：vegetronix.com/Products/VH400/ 规格表。
const int soilAdcPin = A4;    // = GPIO14 = J8 第3脚 = ADC2_CH3；VH400 的 OUT（黑线）

// VH400 输出上限 3.0V，留 100mV 余量当超量程判据。
// 注意 S3 在 11dB 衰减下满量程约 3100mV 且顶部非线性，所以 3100 这个数
// 同时也贴着 ADC 自己的天花板 —— 读到这个值意味着「要么传感器异常，要么 ADC 饱和」，
// 两种都不该当数据用，所以合成一个 SOIL_RANGE 就够了。
const int SOIL_OUT_MAX_MV = 3100;
// VH400 额定最低供电 3.5V（规格表）。低于此值读数不可信，见 readSoilMoisture()。
const int SOIL_UNDERVOLT_MV = 3500;
// 在位判据的两条轨。判「是否被钉在两条轨上」，不判「极差多大」——
// 理由见 readSoilMoisture() 里的长注释。
const int SOIL_RAIL_LO_MV = 150;
const int SOIL_RAIL_HI_MV = 3100;

// 质量位用字符串而不是 enum，有个具体理由：本工程的 main.cpp 是当 .ino 编的
// （getBatteryMv 在 302 行用、496 行才定义，靠 Arduino 预处理自动插原型才过），
// 而那个预处理把原型插在【文件顶部】—— 任何用到 sketch 内自定义类型的函数签名
// 都会在类型声明之前被解析，直接编译失败。
// 两个调用点都只是把它原样写进记录行，没有分支用到类型安全，所以不值得为此
// 另开一个头文件。取值：ok / absent / range。
// ★ 2026-10-30：SD 卡四根线按 StarvedLogger_PCB.kicad_pcb 的网表改正。
//
// 【改之前是错的，而且错了三条】原来是 `SDcardPin = T12`（GPIO12）加裸
// `SPI.begin()`，后者走 Feather variant 的默认值 MOSI=35 SCK=36 MISO=37。
// 对照 J3 实际接线：
//       CS   旧 GPIO12 / 实际 GPIO35   ✗
//       MOSI 旧 GPIO35 / 实际 GPIO36   ✗（旧的 MOSI 正好是实际的 CS）
//       SCK  旧 GPIO36 / 实际 GPIO38   ✗（旧的 SCK 正好是实际的 MOSI）
//       MISO 旧 GPIO37 / 实际 GPIO37   ✓ 只有这条碰巧撞对
// 往 CS 线上发时钟、拿 MOSI 当片选，SD.begin() 不可能成功。
//
// 【来源】J3(Conn_01x08) 脚2/3/4/5 = /CS /DI /DO /CLK，
// 分别连 U1 封装脚 31/32/33/34 = IO35/IO36/IO37/IO38。
// 注意封装脚号不是 GPIO 号。详见 hardware/PINOUT.md。
//
// 【已上板实测】显式 SPI.begin(38,37,36,35) + SD.begin(35,...) 后，
// 写入→读回→逐字节比对连续 14 轮全部 match，文件字节数单调递增。
//
// GPIO35/36/37 在【八线 PSRAM】的 S3 模组上是给 PSRAM 用的、不可做 GPIO。
// 本板是 ESP32-S3-MINI-1（无 PSRAM）所以没问题；换成 R8 之类型号这条总线会整个废掉。
const int SDcardPin = 35;    // /CS  → U1 封装脚 31
const int SD_MOSI   = 36;    // /DI  → U1 封装脚 32（主→卡）
const int SD_MISO   = 37;    // /DO  → U1 封装脚 33（卡→主）
const int SD_SCK    = 38;    // /CLK → U1 封装脚 34
// ★ 2026-10-30：A2(GPIO16) → GPIO2。本板 /BAT_SENSE 网络接 U1 封装脚 6 = GPIO2（ADC1_CH1）。
// 实测佐证：三态扫描里 GPIO2 恒 3118 且 spread=0，是全板唯一的低阻分压输出。
const int batteryAdcPin = 2;
const char* DISPLAY_SENSOR_TYPE = "Soil moisture + DHT11 + AS7343";
const char* DISPLAY_DATA_FILE = "/sensor_log.txt";
const float ADC_VREF = 3.3f;
// ★ 2026-10-30：3.0 → 2.0。网表上 /BAT_SENSE 只接两颗电阻：
// R11 10k 接 +6V、R10 10k 接 GND，分压比 = (10+10)/10 = 2.0。
// 原来的 3.0 和档案里写的「200k/100k 分压」都是【旧台面接线】的参数，不是这块 PCB。
// 按 3.0 算会让电压虚高 50%（6V 的电池显示成 9V），直接影响下面的低电压截止判定。
const float BATTERY_DIVIDER_RATIO = 2.0f;
const float BATTERY_LOW_THRESHOLD_V = 4.0f;

// ★ A5：低电压截止。
//
// 供电是 4 节 AA（标称 6.0V）。碱性电池没有锂电「过放即报废」的问题，
// 所以这里的理由不是保护电池，而是【保护数据】：
// 电压掉到 3.3V LDO 的压差余量以下时，轨会不稳；如果恰好发生在
// SD 写入中途，坏的是文件甚至整张卡——而那是几个月的数据。
//
// 所以到阈值就：刷掉待写数据 → 点亮低电量灯 → 进【无定时唤醒】的深睡。
// 不设定时器意味着它不会再自己醒来采样，只能靠 EXT0（人拨开关）或换电池。
// extern：C++ 里命名空间作用域的 const 默认是【内部链接】，
// 不加 extern 的话 tasks.cpp 链接时找不到它。
extern const float BATTERY_CUTOFF_V = 3.7f;

// ★ A5 修（2026-09-20 上板实测发现）
//
// 【现象】把固件烧进一块【没接电池】的裸板，上电不到 1 秒就永久睡死，
// USB 从系统里彻底消失，esptool 也够不着，只能按 RESET 救。
//
// 【原因】判据写的是 `batteryMv > 0`，本意是「读数有效」。
// 但 batteryAdcPin 悬空时 ADC 不读 0 —— 它读到的是几百 mV 的噪声。
// 于是 `> 0 && < 3700` 成立，节点认为自己没电了，执行永久停机。
//
// 【为什么这在田里是致命的】分压电阻虚焊、接插件松动、电池仓接触不良 ——
// 任何一种都会让 ADC 悬空，节点就把自己变成砖，而且【没有唤醒源】，
// 必须有人走到田里按复位。本来是保护数据的机制，变成了失效机制。
//
// 两道闸：
//   ① 合理性下限：4 节 AA 经 ÷3 分压，哪怕快没电也在 3V 以上。
//      读到低于 1V 说明【没接电池 / ADC 悬空】，不是「电池空了」。
//   ② 连续判定：单次 ADC 毛刺不该让一个田间节点停机。
// ★ 第二次修（第一次的判据是错的，上板又睡死一次才发现）
//
// 第一版下限设 1000mV，依据是「悬空 ADC 读数低」。**这个假设不成立** ——
// 悬空引脚读的是随机的中间值，不是 0 附近。分压比 3:1，ADC 只要落在
// 0.33~1.23V，换算出来就是 1.0~3.7V，正好落进低电量窗口，
// 连续 3 次照样停机。加了连续判定只是把「1 秒睡死」变成「90 秒睡死」。
//
// 【按物理量重新定界】供电是 4 节 AA 碱性电池：
//     满电 6.4V ·  标称 6.0V ·  0.9V/节 = 3.6V 已经耗尽
// 所以 3.7V 截止是对的。但 3.0V（0.75V/节）是**深度放空**，
// 一个还能跑 WiFi 的节点不可能读到这个值 —— 读到就说明【线路断了】，
// 不是电池空了。下限提到 3000mV，可动作窗口变成 3.0~3.7V。
//
// 【再加一道：稳定性】电平本身区分不了悬空和真电压，但**噪声能**：
// 接了电池经分压出来的读数是稳的，悬空引脚会飘。
// 所以不只要连续 3 次低，还要这 3 次的极差小于 300mV。
const int BATTERY_SANITY_FLOOR_MV = 3000;   // 0.75V/节 = 深度放空，读到只能是线路断了
const int BATTERY_LOW_STREAK = 3;           // 连续 3 次
const int BATTERY_STABLE_SPREAD_MV = 300;   // 这 3 次的极差上限——悬空会飘，电池不会

// ★ 2026-12-04：streak/lo/hi 从函数局部 static 挪到 RTC_NOINIT。
//
// 【原来是死代码，从来没生效过】函数局部 static 被链接器放在普通 DRAM
// （实测 0x3fc9d8d8），深睡唤醒重跑 setup() 时 .bss 被清零，而本函数
// 【每轮只被调用一次】—— 所以 streak 永远是 0→1，`1 < 3` 永远成立，
// 到不了 3，永远返回 false。
//
// 2026-11-19 实测佐证：落在停机窗口 [3000,3700) 内的记录有 12 条
// （3676/3640/3595/3550/3545/3619/3624/3531/3466/3371/3228/3038 mV），
// 覆盖 12 小时，一次都没停机，节点一路跑到 2366mV。
//
// 这和 sampleCounter 是同一个 bug：需要跨深睡的状态放在了普通 SRAM。
// 声明在 RTC 状态那一组里（见下面 RTC_STATE_MAGIC 附近）。
RTC_NOINIT_ATTR uint32_t batLowStreak;
RTC_NOINIT_ATTR int32_t  batLowLo;
RTC_NOINIT_ATTR int32_t  batLowHi;

// 返回 true 表示「确实该停机了」。
bool batteryShouldShutdown(int batteryMv) {

#ifdef BENCH_NO_BATTERY
  // ★ 独立开关，不再跟 FORCE_DISPLAY_MODE 绑在一起。
  //
  // 这两个是【两件事】：FORCE_DISPLAY_MODE 是「没接跳线」，
  // BENCH_NO_BATTERY 是「没接电池」。第一版把旁路写在
  // #ifdef FORCE_DISPLAY_MODE 里，结果台面验证时这个函数【一进来就返回】，
  // 下面那两道判据（合理性下限、稳定性）一次都没在真硬件上跑过 ——
  // 而它们恰恰是那个把板子睡死两次的 bug 的修复本身。
  //
  // 耦合两个无关的开关，等于让其中一个永远测不到。
  Serial.printf("[BAT] %d mV (bench: low-battery shutdown disabled)\n", batteryMv);
  return false;
#endif

  if (batteryMv < BATTERY_SANITY_FLOOR_MV) {
    batLowStreak = 0;
    Serial.printf("[BAT] %d mV below sanity floor %d -> NO BATTERY / wiring fault, "
                  "not low battery\n", batteryMv, BATTERY_SANITY_FLOOR_MV);
    return false;                       // 线路断了，绝不停机
  }
  if (batteryMv >= (int)(BATTERY_CUTOFF_V * 1000)) {
    batLowStreak = 0;
    return false;
  }

  if (batLowStreak == 0) { batLowLo = batLowHi = batteryMv; }
  else { if (batteryMv < batLowLo) batLowLo = batteryMv; if (batteryMv > batLowHi) batLowHi = batteryMv; }
  batLowStreak++;

  if (batLowStreak < (uint32_t)BATTERY_LOW_STREAK) {
    Serial.printf("[BAT] %d mV below cutoff (%lu/%d) — waiting for confirmation\n",
                  batteryMv, (unsigned long)batLowStreak, BATTERY_LOW_STREAK);
    return false;
  }
  if (batLowHi - batLowLo > BATTERY_STABLE_SPREAD_MV) {
    Serial.printf("[BAT] readings unstable (spread %ld mV > %d) -> floating pin, "
                  "not a dying battery\n", (long)(batLowHi - batLowLo), BATTERY_STABLE_SPREAD_MV);
    batLowStreak = 0;
    return false;                       // 飘 = 悬空，不是电池在掉电
  }
  return true;
}
DHTesp dht;
SfeAS7343ArdI2C spectralSensor;
uint16_t spectralChannels[ksfAS7343NumChannels];
// const int wakePin   = T6;    // D6 = GPIO6 (used as normal input + DeepSleep wakeup)
bool forever_awake  = false; // never sleep after D6 is triggered

bool sdReady = false;
bool flashReady = false;
bool spectralReady = false;
bool displayModeActive = false;
bool tasksRunning = false;      // ★ A8：四任务是否起来了
bool modePinLowTiming = false;
unsigned long modePinLowStartMs = 0;
// ★ 2026-11-09：RTC_DATA_ATTR → RTC_NOINIT_ATTR，并新增「累计时间」。
//
// 【为什么换 NOINIT】.rtc.data 是【要从 flash 加载】的段（链接脚本里没有
// NOLOAD），`= 0` 这个初值存在固件镜像里，非深睡启动时会被重新写回。
// 也就是说 ESP.restart() / 按复位 / 上电，全都会把计数清零。
//
// 【实测代价】J8 第1脚(GPIO12 = modePin)物理悬空，手在旁边第3脚插拔线就
// 可能让它读到一次 HIGH → restartForModeSwitch() → ESP.restart() → 归零。
// 2026-11-09 实测：8 分钟内发生 4 次，卡上只留下 4 行标记、0 行数据。
//
// .rtc_noinit 是 NOLOAD 段，没有初值要写回，所以只有【真正断电】才丢。
// 代价是上电时内容是随机值，必须自己用幻数判断「初始化过没有」。
// 不用 NVS 是因为那要写 flash，而这是个 starved power 节点。
const uint32_t RTC_STATE_MAGIC = 0x5A4C4F47;   // 'ZLOG'
RTC_NOINIT_ATTR uint32_t rtcStateMagic;
RTC_NOINIT_ATTR uint32_t sampleCounter;
// 距上次落盘累计了多少毫秒。【累计真实时间而不是数轮数】：
// 数轮数要求「每轮多长」是个已知常量，而那正是上面出 22% 偏差的原因。
// 累计实际经过的时长，无论采样快慢、周期改成多少，「一小时一条」都成立。
RTC_NOINIT_ATTR uint32_t msSinceRecord;
// ★ 2026-12-04：累计运行秒数。
//
// 【为什么单独记而不是用 sampleCounter × 周期】下游要重建时间轴，而
// sampleCounter 乘以周期要求读数据的人知道"周期是 60s"这个外部知识，
// 周期一改历史数据就被误读。记录行里直接写 uptime_s，自带单位。
// 用【秒】而不是毫秒：uint32_t 存毫秒 49.7 天就溢出，存秒能到 136 年。
RTC_NOINIT_ATTR uint32_t totalUptimeS;
RTC_NOINIT_ATTR uint32_t uptimeMsRem;   // 不足 1 秒的余量，避免整数除法逐轮丢精度
// 注：batLowStreak / batLowLo / batLowHi 定义在 batteryShouldShutdown() 上方
// （RTC_NOINIT_ATTR 必须挂在第一次声明上，否则 GCC 忽略 section 属性）。
// 热停机状态：1 = 正在等降温，不走常规采样循环。
RTC_NOINIT_ATTR uint32_t thermalHalted;

void initRtcState() {
  if (rtcStateMagic == RTC_STATE_MAGIC) {
    Serial.printf("[RTC] 状态保留：sample=%lu，uptime=%lus，距上次落盘 %lu ms，热停机=%lu\n",
                  (unsigned long)sampleCounter, (unsigned long)totalUptimeS,
                  (unsigned long)msSinceRecord, (unsigned long)thermalHalted);
    return;
  }
  rtcStateMagic = RTC_STATE_MAGIC;
  sampleCounter = 0;
  totalUptimeS = 0;
  uptimeMsRem = 0;
  batLowStreak = 0;
  batLowLo = batLowHi = 0;
  thermalHalted = 0;
  // 冷启动让第一轮【立刻】落一条：给耗电测试一个 t=0 基准，
  // 也免得要等满一小时才能确认落盘链路是通的。
  msSinceRecord = RECORD_INTERVAL_MS;
  Serial.println("[RTC] 冷启动（断过电）：全部状态归零，第一轮立即落盘");
}

// ====================== HELPERS ======================

// ★ A10：OTA 回滚自检。
//
// Arduino 核心已启用 CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE：新固件首次
// 启动时处于 PENDING_VERIFY 状态，initArduino() 会调 verifyOta()——
// 返回 true 就 mark_app_valid 确认，返回 false 就【自动回滚并重启】到旧分区。
//
// 但核心里的 verifyOta() 是 weak 函数，默认无条件 `return true`：
// 只要新固件能跑到 initArduino() 就算通过。这挡得住「根本起不来」，
// 挡不住「能起来但功能坏了」。
//
// 对一个埋在田里、回收成本极高的节点，这个区别是致命的——
// 刷坏了就是报废，没有第二次机会。所以覆盖它，做真实自检。
//
// ⚠️ 核心注释提醒：这函数在启动早期跑，要短、不要阻塞太久。
// 所以这里只做「能不能起来」级别的检查，不碰 2.5s 的 DHT11 时序。
extern "C" bool verifyOta() {
  Serial.println("[OTA] verifying new image...");

  // ★ 这里原本直接 SD.begin 而没有 SPI.begin —— 本函数在启动早期跑，
  // 可能先于 initSdCard()，那时 SPI 还没按本板引脚配过。
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SDcardPin);
  pinMode(SDcardPin, OUTPUT);
  digitalWrite(SDcardPin, HIGH);
  if (!SD.begin(SDcardPin, SPI, 1000000)) {
    Serial.println("[OTA] FAIL: SD not available -> rollback");
    return false;                          // 存储起不来 = 数据会丢，不如退回
  }
  SD.end();

  // 同一个坑：`mv > 0` 挡不住悬空 ADC。分压虚焊会让每次 OTA 都无条件回滚，
  // 而回滚是【静默】的 —— 你只会看到"升级没生效"，查不到为什么。
  int mv = getBatteryMv();
  if (mv >= BATTERY_SANITY_FLOOR_MV && mv < (int)(BATTERY_CUTOFF_V * 1000)) {
    Serial.printf("[OTA] FAIL: battery %d mV too low -> rollback\n", mv);
    return false;                          // 电量不够撑过验证期，别冒险留在新版
  }

  Serial.println("[OTA] image verified, cancelling rollback.");
  return true;
}

// ★ 2026-12-04：事件记录行。
//
// 和测量记录分开：事件行要在【停机前】落盘，那时候一次完整采样跑不完
// （而且过热的时候最不该做的就是再把四条导轨点亮 26 秒）。
// 字段刻意和测量行同构（key=value 逗号分隔），下游用同一个解析器。
String buildEventRecord(const char* event, float boardTempC, int batteryMv) {
  String r = "event=";
  r += event;
  r += ",uptime_s=";
  r += String(totalUptimeS);
  r += ",sample_count=";
  r += String(sampleCounter);
  r += ",board_temp_c=";
  r += String(boardTempC, 4);
  r += ",voltage_mv=";
  r += String(batteryMv);
  r += ",time_ms=";
  r += String(millis());
  return r;
}

// ★ 2026-12-04：过热停机。调用后不返回。
//
// 【唤醒电平要翻过来】ALERT 开漏 + R24 上拉：热=低、降温=高。
// 所以这里等的是【高】—— 热着的时候引脚是低，唤醒条件不成立，芯片一直睡；
// 温度掉到 TLow(40°C) 以下 TMP117 释放引脚，被拉高，唤醒条件成立。
// 如果反过来等低电平，会醒→睡→立刻又醒，变成忙等死循环。
//
// modePin 有效也是高电平，极性相同，所以两个脚共用一个 ANY_HIGH 掩码，
// 不需要 EXT0/EXT1 分开。（ESP32-S3 的 ext1 所有脚共用一个触发电平，
// soc_caps.h 里没有 SOC_PM_SUPPORT_EXT1_WAKEUP_MODE_PER_PIN。）
void enterThermalHalt(float boardTempC, int batteryMv) {
  Serial.printf("[THERM] 板温 %.2f°C 超过 45°C（ALERT 已拉低）—— 停机等降温到 40°C\n",
                boardTempC);
  thermalHalted = 1;
  if (isStorageReady()) {
    writeMeasurementRecord(buildEventRecord("overheat", boardTempC, batteryMv));
  }
  digitalWrite(batteryLedPin, HIGH);     // 现场肉眼可见
  setPeripheralSwitches(false);          // 断外设，减少自发热
  Serial.flush();

  const uint64_t mask = (1ULL << (int)alertPin) | (1ULL << (int)modePin);
  esp_sleep_enable_ext1_wakeup(mask, ESP_EXT1_WAKEUP_ANY_HIGH);
  // ALERT 有外部上拉 R24，不要开片内拉 —— 片内下拉会和它形成常通分压支路。
  rtc_gpio_pullup_dis(alertPin);
  rtc_gpio_pulldown_dis(alertPin);
  // modePin 物理悬空，仍然需要下拉住，否则浮空噪声会假唤醒。
  rtc_gpio_pulldown_en(modePin);
  rtc_gpio_pullup_dis(modePin);

  // ★ 兜底定时唤醒。论证照抄下面 enterLowBatteryShutdown()：
  // 唯一唤醒源是 ALERT 的话，TMP117 坏掉 / ALERT 线断 / 温度就是不降，
  // 都会让节点永久睡死、必须人工去现场。6 小时醒一次读个引脚再睡，
  // 占空比接近 0，换来的是【可恢复】。
  esp_sleep_enable_timer_wakeup(6ULL * 3600ULL * 1000000ULL);
  esp_deep_sleep_start();
}

// ★ A5：电量到底线时的收尾动作。调用后不返回。
void enterLowBatteryShutdown(int batteryMv) {
  Serial.printf("[BAT] %d mV below cutoff %.2f V — flushing and halting.\n",
                batteryMv, BATTERY_CUTOFF_V);
  digitalWrite(batteryLedPin, HIGH);

  // ★ 2026-12-04：停机【前】落一条终局记录。
  //
  // 原来这个函数一行卡都没写 —— 而上面那句注释（"在写卡之前判，确保还有电落盘"）
  // 说的是判定时机，不是真的写了。后果：到达截止时卡上最后一条记录可能是
  // 59 分钟之前的，而且没有任何一行写明"我在跑了 X 小时、电压 Y mV 时停机了"。
  // 对"测最大工作时间"这个目标，那恰好就是要的那个数字。
  if (isStorageReady()) {
    float t = 0.0f;
    bool ok = readTmp117(t);             // TMP117 直供、不受 SSR 影响，这时还能读
    writeMeasurementRecord(buildEventRecord("battery_cutoff", ok ? t : NAN, batteryMv));
  }

  setPeripheralSwitches(false);          // 再断外设，减少残余放电
  Serial.flush();

  // ★ 改：留一个【很长周期】的定时唤醒，而不是彻底不醒。
  //
  // 原设计是无唤醒源，理由是「不会再自己醒来采样」。但那等于
  // 把「需要人工干预」写死进固件 —— 而碱性电池在低温下电压会回升，
  // 白天升温后可能又能撑一阵；分压虚焊修好后也该能自己恢复。
  //
  // 6 小时醒一次只是读个 ADC 再睡，占空比接近 0，
  // 对续航的影响可以忽略，换来的是【可恢复】。
  esp_sleep_enable_timer_wakeup(6ULL * 3600ULL * 1000000ULL);
  esp_deep_sleep_start();
}

// ★ A6：资源水位。诊断「跑久了会不会崩」只能靠这个，不能靠推测。
//
// getMinFreeHeap() 是【历史最低值】——它回答的是「最危险的那一刻离
// OOM 还有多远」，比当前空闲值有用得多。栈水位同理：uxTaskGetStack-
// HighWaterMark 返回的是该任务栈的历史最小剩余字节。
void logResourceWatermark(const char* tag) {
  Serial.printf("[MEM] %s heap=%u min=%u largest=%u stack_free=%u\n",
                tag,
                ESP.getFreeHeap(),
                ESP.getMinFreeHeap(),                        // 历史最低 ← 关键
                ESP.getMaxAllocHeap(),                       // 最大连续块 ← 看碎片
                uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t));
}

// ★ A4：Task WDT。田里的节点卡死 = 报废，只能人去拔电池。
//
// Arduino 默认【关掉】了 task WDT（原型阶段谁也不想跑着跑着被复位），
// 但生产设备必须有人盯着「卡死」这件事：SD 总线卡住、传感器不应答、
// 某个 while 等不到条件——这些都不会自己恢复。
//
// 采样态与显示态的超时不同：采样一轮含 2.5s 的外设稳定与 DHT11 时序，
// 显示态则是持续响应 HTTP。所以由调用方给超时值。
#include "esp_task_wdt.h"

void watchdogBegin(uint32_t timeout_s) {
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t cfg = {
      .timeout_ms = timeout_s * 1000,
      .idle_core_mask = 0,          // 不监控 idle 任务
      .trigger_panic = true,        // 超时直接 panic 复位（现场会进 coredump）
  };
  esp_task_wdt_reconfigure(&cfg);
#else
  esp_task_wdt_init(timeout_s, true);
#endif
  esp_task_wdt_add(NULL);           // 把当前任务纳入监控
  Serial.printf("[WDT] armed, timeout=%us\n", timeout_s);
}

void watchdogFeed() { esp_task_wdt_reset(); }
// ★ 2026-10-30 重写。原来这里对 switch1/2/3Pin 做 digitalWrite，而在本板上：
//     switch1Pin = T10 = GPIO10 -> /I2C_SDA 5v
//     switch2Pin = T6  = GPIO6  -> 网表里根本没有 IO6（未连接）
//     switch3Pin = T9  = GPIO9  -> /I2C_SCL 3.3V      ★
// 等于把两条 I2C 线当推挽输出在驱动。三个脚在本板上【没有一个是电源开关】——
// 真正的外设供电是四路 ASSR-1218 固态继电器（见 enableSensorRails）。
//
// 【为什么以前没炸】logger 模式每次深睡醒来 setup() 重跑、Wire.begin() 把引脚
// 抢回去，所以侥幸能用。但四任务模式里每轮采样结束会调 (false)，
// 把 SCL 钳在 LOW 且之后没有 Wire.begin —— I2C 从此再也起不来。
void setPeripheralSwitches(bool enabled) {
  enableSensorRails(enabled);
}

// modePin(GPIO12) is the single hardware mode selector for the whole firmware:
// - LOW  => sensor logger mode
// - HIGH => local display gateway mode
bool isDisplayModeRequested() {
#ifdef FORCE_DISPLAY_MODE
  // 测试钩子：常驻模式要求 modePin(GPIO12) 拉高，而那需要一根跳线。
  // 开这个宏可以在没有跳线的台面上验证四任务架构本身。
  // 只由 -DFORCE_DISPLAY_MODE 打开，正常构建里这段不存在。
  return true;
#endif
  return digitalRead((int)modePin) == HIGH;
}

void printWakeupReason() {
  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  switch (cause) {
    case ESP_SLEEP_WAKEUP_EXT0:
      Serial.println("[WAKE] Wakeup caused by EXT0 (GPIO12 HIGH).");
      break;
    case ESP_SLEEP_WAKEUP_TIMER:
      Serial.println("[WAKE] Wakeup caused by timer.");
      break;
    default:
      Serial.printf("[WAKE] Wakeup was not caused by deep sleep: %d\n", (int)cause);
      break;
  }
}

// Logger mode uses both wake sources:
// 1. timer wakeup for the next sampling cycle
// 2. EXT0 wakeup on modePin(GPIO12) HIGH so the user can force display mode while asleep
void configureWakeSources(uint32_t sleepMs) {
  esp_sleep_enable_timer_wakeup((uint64_t)sleepMs * 1000ULL);
  esp_sleep_enable_ext0_wakeup(modePin, 1);

  // ★ 2026-10-30：深睡期间把 modePin 焊盘下拉住。
  //
  // 【实测现象】串口里出现 "[WAKE] Wakeup caused by EXT0 (GPIO12 HIGH)"，
  // 而当时【没有任何人碰那个脚】—— modePin 换到 GPIO12(J8 脚1) 后物理悬空，
  // 浮空噪声把 EXT0 触发了，本该睡 10 秒的节点被随机叫醒。
  // 对低功耗节点这是实打实的电量损失。
  //
  // setup() 里那句 pinMode(INPUT_PULLDOWN) 只管普通 GPIO 外设，
  // 一进深睡数字外设就掉电，拉电阻跟着失效。要让它在睡眠中继续有效，
  // 必须配 RTC 焊盘 —— 这也是 modePin 当初必须选 RTC GPIO(0~21) 的原因之一。
  rtc_gpio_pulldown_en(modePin);
  rtc_gpio_pullup_dis(modePin);
}

// A reboot is the cleanest way to switch modes at runtime because setup()
// re-runs the same initialization path and re-evaluates modePin.
void restartForModeSwitch(const char* reason) {
  Serial.println(reason);
  Serial.flush();
  delay(100);
  ESP.restart();
}

// awakeMs 由调用方传入而不是在这里取 millis()：打印的必须是【实际参与
// 睡眠时长计算的那个值】，否则日志里 醒+睡 不等于周期，核对时会误判成 bug。
void enterTimedDeepSleep(uint32_t awakeMs, uint32_t sleepMs) {
  Serial.printf("[SLEEP] 本轮醒了 %lu ms + 睡 %lu ms = %lu ms（周期目标 %lu ms）\n",
                (unsigned long)awakeMs, (unsigned long)sleepMs,
                (unsigned long)(awakeMs + sleepMs),
                (unsigned long)CYCLE_PERIOD_MS);
  configureWakeSources(sleepMs);
  Serial.println("[SLEEP] Entering deep sleep now.");
  Serial.flush();
  delay(100);
  esp_deep_sleep_start();
}

// ---- I2C 总线（GPIO8=SDA / GPIO9=SCL，总线自带 4.7k 上拉）----
// 单独成函数：这条总线上挂着两个来源完全不同的器件 ——
// TMP117 是板载、+3.3V 直供、永远在线；AS7343 是插在 J6 上、受 U6 继电器(GPIO33)控制。
// 总线初始化必须早于两者，且不能埋在任何一个器件的 init 里。
void initI2cBus() {
  Wire.begin(8, 9);
  Wire.setClock(100000);
  Serial.println("[I2C] bus up on SDA=8 SCL=9 @100kHz");
}

// ---- TMP117 板载温度传感器（U2 @ 0x48）----
// 不引库：寄存器就三个，裸 I2C 比多一个依赖干净。
//   0x00 温度结果  16 位有符号，7.8125 m°C/LSB
//   0x0F 器件 ID   固定 0x0117
// 2026-10-30 上板实测：ID 读回 0x0117，31.8~32.1°C，抖动 24~101 m°C，23 轮零失败。
const uint8_t TMP117_ADDR      = 0x48;   // ADD0 接 GND
const uint8_t TMP117_REG_TEMP  = 0x00;
const uint8_t TMP117_REG_CFG   = 0x01;
const uint8_t TMP117_REG_THIGH = 0x02;
const uint8_t TMP117_REG_TLOW  = 0x03;
const uint8_t TMP117_REG_ID    = 0x0F;
const uint16_t TMP117_DEVICE_ID = 0x0117;
bool tmp117Ready = false;

// ★ 2026-12-04：过热停机用的 Therm 模式配置。
//
// 数据表 SNOSD82D 的 7.4.4.2 Therm Mode：
//   "sets the HIGH_Alert status flag ... if the temperature exceeds the value in
//    the high limit register. When set, the device clears the HIGH_Alert status
//    flag if the conversion result goes below the value in the low limit register.
//    Thus, the difference between the high and low limits effectively acts like a
//    hysteresis."
//   "the ALERT pin cannot be cleared by performing an I2C read of the configuration
//    register or by performing an SMBus alert response command."
//
// 【为什么必须 Therm 而不是出厂默认的 Alert 模式】Alert 模式下 ALERT 引脚要靠
// 「读配置寄存器」才能解除 —— 而深睡期间 MCU 不可能去读。Therm 模式的引脚是
// 纯粹的温度状态，睡多久都不影响，这正是"等降温再唤醒"需要的原语。
//
// 配置字：出厂默认 0x0220（MOD=00 连续转换、CONV=100 → 1s、AVG=01 八次平均、
// POL=0 低有效、DR/Alert=0 反映报警标志），只需把 bit4 (T/nA) 置 1。
const uint16_t TMP117_CFG_THERM = 0x0220 | (1u << 4);   // = 0x0230
// 限值：1 LSB = 7.8125 m°C，二进制补码。45°C → 0x1680，40°C → 0x1400。
// 两者之差 5°C 就是回差 —— 回差由【我们】设定，不是器件固定值。
const uint16_t TMP117_THIGH_RAW = 0x1680;   // 45.0 °C
const uint16_t TMP117_TLOW_RAW  = 0x1400;   // 40.0 °C

static bool tmp117Read16(uint8_t reg, uint16_t& out) {
  Wire.beginTransmission(TMP117_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;   // repeated start
  if (Wire.requestFrom((int)TMP117_ADDR, 2) != 2) return false;
  out = ((uint16_t)Wire.read() << 8) | Wire.read();     // 大端
  return true;
}

static bool tmp117Write16(uint8_t reg, uint16_t val) {
  Wire.beginTransmission(TMP117_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(val >> 8));     // 大端
  Wire.write((uint8_t)(val & 0xFF));
  return Wire.endTransmission() == 0;
}

// 写进去再读回来比对。【只看 endTransmission 的返回值不够】——
// 那只说明从机应答了地址和字节，不说明寄存器真的变成了那个值。
// 这就是本项目反复栽的那个形状，所以每一个写都带回读。
static bool tmp117WriteVerify(uint8_t reg, uint16_t val, const char* what) {
  if (!tmp117Write16(reg, val)) {
    Serial.printf("[TMP117] 写 %s (0x%02X) 总线失败\n", what, reg);
    return false;
  }
  uint16_t back = 0;
  if (!tmp117Read16(reg, back)) {
    Serial.printf("[TMP117] 回读 %s (0x%02X) 失败\n", what, reg);
    return false;
  }
  // 配置寄存器高 4 位是只读状态标志（HIGH_Alert/LOW_Alert/Data_Ready/EEPROM_Busy），
  // 会随转换变化，比对时必须屏蔽掉，否则回读永远"不符"。
  uint16_t mask = (reg == TMP117_REG_CFG) ? 0x0FFF : 0xFFFF;
  if ((back & mask) != (val & mask)) {
    Serial.printf("[TMP117] %s 回读不符：写 0x%04X 读回 0x%04X（掩码 0x%04X）\n",
                  what, val, back, mask);
    return false;
  }
  Serial.printf("[TMP117] %s = 0x%04X 已确认\n", what, val);
  return true;
}

bool initTmp117() {
  uint16_t id = 0;
  if (!tmp117Read16(TMP117_REG_ID, id)) {
    Serial.println("[TMP117] no response at 0x48.");
    return false;
  }
  // ★ 判据是器件 ID，不是「地址有应答」。
  // 地址应答只说明总线上有东西；读到 0x0117 才说明那东西是 TMP117。
  // 这是今天反复撞到的那个形状的解药：「调用没报错」≠「拿到的是对的东西」。
  if (id != TMP117_DEVICE_ID) {
    Serial.printf("[TMP117] wrong device id 0x%04X (expect 0x%04X).\n", id, TMP117_DEVICE_ID);
    return false;
  }
  // ★ 2026-12-04：每次启动都重写限值和配置。
  //
  // 【为什么每次都写】这些值默认只写进【易失寄存器】，不进 EEPROM
  // （数据表：EEPROM 默认锁定，"any I2C writes to the register map locations are
  // performed only on the volatile registers"）。断电就回到出厂默认，而出厂默认是
  //     THigh = 0x6000 = 192 °C    TLow = 0x8000 = −256 °C
  // 两个都在量程极端，ALERT 永远不会触发 —— 也就是说不写就等于没有这个功能。
  //
  // 【顺序】先写限值再写配置：配置一旦进 Therm 模式就开始按限值比较，
  // 限值还是默认值的那一瞬间会按 192°C 判，虽然无害但没必要。
  if (!tmp117WriteVerify(TMP117_REG_THIGH, TMP117_THIGH_RAW, "THigh(45C)")) return false;
  if (!tmp117WriteVerify(TMP117_REG_TLOW,  TMP117_TLOW_RAW,  "TLow(40C)"))  return false;
  if (!tmp117WriteVerify(TMP117_REG_CFG,   TMP117_CFG_THERM, "CFG(Therm)")) return false;

  Serial.println("[TMP117] ready, id=0x0117, Therm 模式 45/40C。");
  return true;
}

bool readTmp117(float& degC) {
  if (!tmp117Ready) return false;
  uint16_t v;
  if (!tmp117Read16(TMP117_REG_TEMP, v)) {
    Serial.println("[TMP117] read failed.");
    return false;
  }
  degC = (int16_t)v * 0.0078125f;
  Serial.printf("[TMP117] Board temperature: %.4f C\n", degC);
  return true;
}

// ★ 2026-11-09：VH400 电压 → 体积含水量(VWC %)。
//
// 官方分段线性曲线，抄自 vegetronix.com/Products/VH400/VH400-Piecewise-Curve
// 【是 5 段不是 4 段】—— 官方页面自己把标题写成 "4 segents"（原文拼写如此），
// 但下面实际列了 5 条方程。网上到处转载的版本普遍漏掉最后一段。
//
// 最后一段官方明确标注是近似值：">50% VWC"，而且页面说"多数土壤持水量低于
// 50%，所以曲线到 2.2V 为止"。2.2V 以上的读数要当估计值看，不要当测量值。
// 【已验算】四个接缝两侧最大差 0.014%，0~3V 全程单调，端点落在 10/15/40/50/100%
// 这些整数上 —— 系数抄错任何一个都会让接缝跳开，所以这是个有效的自检。
//
// 【会返回负值】0.1V 以下官方公式给负数（0V → -1.00%）。【故意不截断】：
// 截断到 0 是造数据，而负值本身是有信息的 ——「读数在曲线干端以下」。
// 下游看到 -1% 不是 bug，是传感器在干透的土里或空气中。
float vh400VwcPercent(float v) {
  if (v < 0.0f)  v = 0.0f;
  if (v <= 1.10f) return 10.00f * v -  1.00f;
  if (v <= 1.30f) return 25.00f * v - 17.50f;
  if (v <= 1.82f) return 48.08f * v - 47.50f;
  if (v <= 2.20f) return 26.32f * v -  7.89f;
  return               62.50f * v - 87.50f;   // >50% VWC，官方标注为近似
}

// ★ 2026-11-09：读 VH400，带在位检测。
//
// 【为什么必须有在位检测】悬空的 GPIO14 实测稳定返回 raw≈1189（约 0.96V），
// 这个值【正好落在 VH400 的有效量程中段】，换算出来约 8.6% VWC —— 看着完全
// 像一条正常数据。光看数值永远分不出「传感器在工作」和「线掉了」。
// 这是本项目栽过五次的同一个形状：「调用没报错」≠「动作生效了」。
//
// 【判据：两条轨是否同时被钉住】给引脚加片内下拉、再加片内上拉，各读一次：
//   · 悬空        → 下拉拉到 ≈0V，上拉拉到 ≈3300mV，【两条轨都钉住】
//   · VH400 在位  → 输出阻抗 10k，至少有一条轨钉不住
// 所以判据是 (vDown < 150mV) AND (vUp > 3100mV)。
//
// 【为什么不用「极差 > 阈值」】第一版就是那么写的（阈值 1500mV），错了。
// 那个阈值依赖「片内上下拉约 45k」这个我没验证过的数字：
//     45k → 在位极差 3300*10/55 ≈  600mV   阈值之下，判对
//     10k → 在位极差 3300*10/20 ≈ 1650mV   【超过 1500，误判成悬空】
// 片内拉阻芯片间差异很大，而误判的后果是最坏的那种 —— 传感器明明在工作，
// 每轮都报 absent、vwc_pct 恒 nan，我加的"安全检查"把好数据杀掉。
//
// 换成判两条轨之后，10k 源阻抗不可能同时被拉到两条轨，所以对任意片内拉阻
// （10k~80k 扫过）× 任意 VH400 输出（0~3V 扫过）共 20 种组合全部判对，
// 真悬空也判对。判据不再依赖任何未验证的数字。
//
// 这项检查【每轮都做】而不是只在开机做一次 —— 松线是会在运行中发生的，
// AS7343 那次就是这么耗掉大半天的。每轮多 3 次 analogRead，成本可以忽略。
// batteryMv 必须由调用方先量好传进来 —— VH400 是全板唯一直接吃原始电池
// 电压的传感器（J7 的 /6v Sensor 来自 +6V，不经 LDO），它的额定最低供电是
// 3.5V（Vegetronix 规格表 'Supply Voltage: 3.5V to 20 VDC'）。
const char* readSoilMoisture(int& mv, float& vwcPct, int batteryMv) {
  mv = 0;
  vwcPct = 0.0f;

  // ★ 2026-12-04：欠压判据。
  //
  // 【为什么必须有】2026-11-19 那次实测，电池低于 3600mV 的 12 条记录里，
  // soil_mv 与 voltage_mv 的相关系数 r = 0.981 —— 读数在跟着供电走，不再反映
  // 土壤。末段看起来像"土壤从 74% 干到 10%"，其实是传感器在欠压崩塌。
  // 而当时 soil_q 全程报 ok，因为原判据只查引脚（悬空/超量程），【不查供电】。
  //
  // 阈值取规格书的 3500 而不是实测崩塌点（2860~2694mV 之间）：宁可把
  // 2860~3500 这段标成可疑（那段其实还能用），也不要放过已经失真的数据。
  if (batteryMv < SOIL_UNDERVOLT_MV) {
    Serial.printf("[SOIL] 欠压：电池 %dmV < VH400 最低供电 %dmV —— 读数不可信\n",
                  batteryMv, SOIL_UNDERVOLT_MV);
    return "undervolt";
  }

  pinMode(soilAdcPin, INPUT_PULLDOWN);
  int vDown = (int)analogReadMilliVolts(soilAdcPin);
  pinMode(soilAdcPin, INPUT_PULLUP);
  int vUp   = (int)analogReadMilliVolts(soilAdcPin);
  pinMode(soilAdcPin, INPUT);
  int spread = vUp - vDown;

  if (vDown < SOIL_RAIL_LO_MV && vUp > SOIL_RAIL_HI_MV) {
    Serial.printf("[SOIL] 悬空：下拉 %dmV<%d 且 上拉 %dmV>%d，两条轨都被钉住 —— 线没接或掉了\n",
                  vDown, SOIL_RAIL_LO_MV, vUp, SOIL_RAIL_HI_MV);
    return "absent";
  }

  // VH400 输出阻抗 10k，对 SAR ADC 偏高：采样电容充不满会让第一次读数偏低。
  // 丢掉第一次，再取 5 次的中位数（中位数而非均值 —— 对偶发尖刺不敏感）。
  (void)analogReadMilliVolts(soilAdcPin);
  int samples[5];
  for (int i = 0; i < 5; i++) {
    samples[i] = (int)analogReadMilliVolts(soilAdcPin);
  }
  for (int i = 1; i < 5; i++) {              // 插入排序，5 个元素不值得上 qsort
    int key = samples[i], j = i - 1;
    while (j >= 0 && samples[j] > key) { samples[j + 1] = samples[j]; j--; }
    samples[j + 1] = key;
  }
  mv = samples[2];

  if (mv > SOIL_OUT_MAX_MV) {
    Serial.printf("[SOIL] 超量程：%dmV > VH400 输出上限 %dmV（下拉 %d / 上拉 %d）\n",
                  mv, SOIL_OUT_MAX_MV, vDown, vUp);
    return "range";
  }

  vwcPct = vh400VwcPercent((float)mv / 1000.0f);
  Serial.printf("[SOIL] %dmV -> VWC %.1f%%（下拉 %d / 上拉 %d，极差 %d）\n",
                mv, vwcPct, vDown, vUp, spread);
  return "ok";
}

int getBatteryMv() {
  int raw = analogRead(batteryAdcPin);
  float vadc = ((float)raw / 4095.0f) * ADC_VREF;
  float vbat = vadc * BATTERY_DIVIDER_RATIO;
  int batteryMv = (int)(vbat * 1000.0f);

  Serial.print("[BAT] RAW=");
  Serial.print(raw);
  Serial.print(" Vbat=");
  Serial.print(vbat, 3);
  Serial.println(" V");

  digitalWrite(batteryLedPin, vbat < BATTERY_LOW_THRESHOLD_V ? HIGH : LOW);
  Serial.printf("[BAT] LOW_BAT_LED(GPIO%d)=%s\n", batteryLedPin,
                vbat < BATTERY_LOW_THRESHOLD_V ? "HIGH" : "LOW");

  return batteryMv;
}

// ★ 2026-12-04：返回质量位字符串而不是 bool，并把库的错误码带出来。
//
// 【为什么要错误码】2026-11-15~19 那次实测，DHT11 连续 28 小时 read_fail
// （sample_count 3841–5461）然后自行恢复。两个假设都说得通：
//     雨水直接接触   → 水膜桥接数据线，或进外壳使湿敏元件饱和
//     J5 接触不良    → 10/30 那次同一传感器同一插座的真因就是线松
// 两者的处理完全不同（防水罩 vs 重新压接），而我们【分不出来】——
// 因为 getStatus() 的返回值被丢掉了：
//     ERROR_TIMEOUT   根本没收到波形   → 线断 / 没供电 / 接触不良
//     ERROR_CHECKSUM  收到但校验错     → 信号被干扰 / 内部受潮
// 这条教训 10/30 就写进注释了，但没写进代码。现在落到记录行的 dht_err 字段。
//
// errStr 输出 "OK" / "TIMEOUT" / "CHECKSUM"（库 getStatusString() 的原值）。
const char* readDht11(float& temperatureC, float& humidity, const char*& errStr) {
  Serial.println("[DHT11] Reading...");
  TempAndHumidity data = dht.getTempAndHumidity();
  humidity = data.humidity;
  temperatureC = data.temperature;
  errStr = dht.getStatusString();

  // ★ 2026-10-30：判据补一条「湿度为 0 也算失败」。
  //
  // 【为什么不能只判 isnan】归因固件实测，传感器那一路断电再上电之后：
  //     i=1  err=TIMEOUT  t=nan  h=nan      ← isnan 挡得住
  //     i=2  err=OK       t=0.8  h=0.0      ← ★ 库说成功，数据是垃圾
  //     i=3  err=OK       t=26.8 h=22.0     ← 第三次才真有效
  // 第二次那种「成功的垃圾」里 getStatus() 返回 ERROR_NONE、isnan() 也过得去。
  // 而项目每轮采样之间都会断电（深睡前 setPeripheralSwitches(false)），
  // 所以每次醒来都会撞上它。
  //
  // 【为什么只判湿度】第一版写的是 h==0 && t==0 —— 要两个都为零，
  // 而实测的垃圾是 t=0.60 h=0.00，温度不为零，&& 不成立就放行了。
  // DHT11 的湿度量程是 20~90%RH，h=0 本身就超规格，只判湿度足够且更严。
  //
  // 不加重试、不加延时：实测加 2.4s 的重试与重新 setup 完全无效。
  // （当时读不出的真实原因是一根线松了，不是时序。）
  if (isnan(humidity) || isnan(temperatureC) || humidity <= 0.0f) {
    Serial.printf("[DHT11] 读失败（err=%s）\n", errStr);
    return "read_fail";
  }

  // ★ 2026-12-04：量程判据。
  //
  // DHT11 额定湿度 20~90%RH、温度 0~50°C（库里 getLowerBoundHumidity() 等
  // 对 DHT11 返回的就是这几个数）。11 月那次实测有 14 条记录湿度读到 95~96%，
  // 全都标着 dht_q=ok —— 等于在给超规格的数据背书。而按"雨水"这个假设，
  // 失败前那段高湿读数本身可能就是受潮的产物，不是真实环境值。
  //
  // 【仍然把数值写进记录】而不是换成 nan：超量程的读数有参考价值
  // （至少说明"非常湿"），丢掉反而损失信息。标出来，让下游自己决定要不要用。
  const float hLo = (float)dht.getLowerBoundHumidity();
  const float hHi = (float)dht.getUpperBoundHumidity();
  const float tLo = (float)dht.getLowerBoundTemperature();
  const float tHi = (float)dht.getUpperBoundTemperature();
  if (humidity < hLo || humidity > hHi || temperatureC < tLo || temperatureC > tHi) {
    Serial.printf("[DHT11] 超量程：%.1fC/%.1f%%（额定 %.0f~%.0fC / %.0f~%.0f%%）\n",
                  temperatureC, humidity, tLo, tHi, hLo, hHi);
    return "out_of_range";
  }

  Serial.print("[DHT11] Temperature: ");
  Serial.print(temperatureC);
  Serial.print(" C, Humidity: ");
  Serial.print(humidity);
  Serial.println(" %");
  return "ok";
}

bool initSpectralSensor() {
  Serial.println("[AS7343] Initializing...");
  // I2C 总线已由 setup() 的 initI2cBus() 初始化 —— 不在这里 begin。
  // 原因：TMP117(U2) 和 AS7343 共用这条总线，但 TMP117 是 +3.3V 直供、
  // 永远在线，不该因为 AS7343 初始化失败或顺序调整就读不到。
  Wire.setClock(100000);

  if (!spectralSensor.begin(0x39, Wire)) {
    Serial.println("[AS7343] begin failed.");
    return false;
  }
  if (!spectralSensor.powerOn()) {
    Serial.println("[AS7343] powerOn failed.");
    return false;
  }
  if (!spectralSensor.setAutoSmux(AUTOSMUX_18_CHANNELS)) {
    Serial.println("[AS7343] setAutoSmux failed.");
    return false;
  }
  if (!spectralSensor.enableSpectralMeasurement()) {
    Serial.println("[AS7343] enableSpectralMeasurement failed.");
    return false;
  }

  Serial.println("[AS7343] Sensor ready.");
  return true;
}

int readSpectralChannels(uint16_t* channels, size_t channelCapacity) {
  if (!spectralReady) {
    return 0;
  }

  if (!spectralSensor.readSpectraDataFromSensor()) {
    Serial.println("[AS7343] readSpectraDataFromSensor failed.");
    return 0;
  }

  int count = spectralSensor.getData(channels);
  if (count > (int)channelCapacity) {
    count = (int)channelCapacity;
  }

  Serial.print("[AS7343] Channels: ");
  for (int i = 0; i < count; i++) {
    Serial.print(channels[i]);
    if (i + 1 < count) {
      Serial.print(",");
    }
  }
  Serial.println();
  return count;
}

bool initSdCard() {
  Serial.printf("[SD] Initializing with CS=%d SCK=%d MISO=%d MOSI=%d...\n",
                SDcardPin, SD_SCK, SD_MISO, SD_MOSI);
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SDcardPin);   // 必须显式指定：默认值是 Feather 的，和本板不符
  pinMode(SDcardPin, OUTPUT);
  digitalWrite(SDcardPin, HIGH);
  if (!SD.begin(SDcardPin, SPI, 1000000)) {
    Serial.println("[SD] SD.begin failed.");
    return false;
  }
  Serial.println("[SD] SD.begin OK.");
  return true;
}

bool initFlashStorage() {
  Serial.println("[FFat] Mounting flash storage...");
  if (!FFat.begin(true)) {
    Serial.println("[FFat] FFat.begin failed.");
    return false;
  }
  Serial.println("[FFat] FFat mounted OK.");
  return true;
}

bool isStorageReady() {
  return STORAGE_MODE == 0 ? sdReady : flashReady;
}

const char* getStorageName() {
  return STORAGE_MODE == 0 ? "SD" : "FFat";
}

String getDisplayStorageLabel() {
  return STORAGE_MODE == 0 ? "SD card log" : "FFat flash files";
}

String buildMeasurementRecord(
  int soilMv,
  float vwcPct,
  const char* soilQ,
  int batteryMv,
  float temperatureC,
  float humidity,
  const char* dhtQ,
  const char* dhtErr,
  const uint16_t* channels,
  int channelCount,
  float boardTempC,
  bool tmpOk
) {
  time_t now = time(nullptr);
  struct tm timeinfo;
  String record;

  record += "time_ms=";
  record += String(millis());
  if (now > 1700000000 && localtime_r(&now, &timeinfo) != nullptr) {
    char timestamp[24];
    snprintf(
      timestamp,
      sizeof(timestamp),
      "%04d-%02d-%02d %02d:%02d:%02d",
      timeinfo.tm_year + 1900,
      timeinfo.tm_mon + 1,
      timeinfo.tm_mday,
      timeinfo.tm_hour,
      timeinfo.tm_min,
      timeinfo.tm_sec
    );
    record += ",time=";
    record += timestamp;
  }
  record += ",sensor=";
  record += DISPLAY_SENSOR_TYPE;
  record += ",sample_count=";
  record += String(sampleCounter);
  // ★ 2026-12-04：累计运行秒数。
  //
  // 【为什么要这个字段】time_ms 是 millis()，而 millis() 每次深睡唤醒后从 0
  // 重新开始，所以每条记录的 time_ms 都是约 24520 —— 完全不能用来算经过了多久。
  // 11 月那次 101 小时的数据，重建时间轴只能靠 sample_count × 60s，而那要求
  // 读数据的人知道"周期是 60s"这个外部知识，周期一改历史数据就被误读。
  record += ",uptime_s=";
  record += String(totalUptimeS);
  // ★ 2026-11-09：moisture= 换成三个字段。
  //
  // 【为什么改名而不是沿用 moisture=】旧字段装的是 12bit 原始 ADC 码（0~4095），
  // 新的装毫伏。如果沿用同一个名字，下游解析脚本会把 900mV 当成原始码 900
  // 继续算，不报错、结果全错。改名是让下游【必须注意到】语义变了。
  //
  // 【为什么原始 mV 和 VWC 都留】vwc_pct 是用官方分段曲线从 soil_mv 推导的。
  // 曲线将来可能要按本地土壤标定（官方曲线是通用土），原始电压丢了就没法重算。
  // 原则：落盘保留测量值，推导值可以重算。
  record += ",soil_mv=";
  record += String(soilMv);
  record += ",vwc_pct=";
  record += (strcmp(soilQ, "ok") == 0) ? String(vwcPct, 1) : String("nan");
  record += ",soil_q=";
  record += soilQ;
  record += ",voltage_mv=";
  record += String(batteryMv);
  // ★ A7：显式的数据质量位。
  //
  // 原来读失败写 "nan"，但下游分不清三件事：传感器读失败、传感器真的
  // 返回了 NaN、解析出错。在 esp32-autoflash 的评测里正好栽过同一个坑
  // ——「读数恒 0」到底是代码写坏了还是传感器坏了，只看数值无法归因。
  // 带上质量位，归因就从「猜」变成「读一个字段」。
  // 读失败才写 nan；超量程【仍然写数值】并靠 dht_q 标出来，
  // 理由见 readDht11() 里那段 —— 超量程的读数有参考价值，丢掉损失信息。
  const bool dhtGotValue = (strcmp(dhtQ, "read_fail") != 0);
  record += ",temp_c=";
  record += dhtGotValue ? String(temperatureC, 1) : String("nan");
  record += ",humidity=";
  record += dhtGotValue ? String(humidity, 1) : String("nan");
  record += ",dht_q=";
  record += dhtQ;
  // 库的错误码原值：OK / TIMEOUT / CHECKSUM。两者指向完全不同的排查路线。
  record += ",dht_err=";
  record += dhtErr;
  // ★ A3：时钟来源。没对过时只有相对时间（time_ms + 采样序号），
  // 下游据此判断 time= 字段可不可信，而不是看到有值就当真。
  // ★ 2026-10-30 新增：TMP117 板载温度。和 DHT11 的 temp_c 是两回事 ——
  // DHT11 量的是 J5 外接探头处的环境温度，TMP117 焊在板上、量的是板子自身温度
  // （实测比室温高几度，挨着 ESP32 有自热）。两个都留着，别合并。
  // 质量位同样显式给，理由见上面 A7 那条。
  record += ",board_temp_c=";
  record += tmpOk ? String(boardTempC, 4) : String("nan");
  record += ",tmp_q=";
  record += tmpOk ? "ok" : "read_fail";
  record += ",clk=";
  record += (now > 1700000000) ? "synced" : "uptime_only";
  record += ",spectral=";
  if (channelCount > 0) {
    for (int i = 0; i < channelCount; i++) {
      record += String(channels[i]);
      if (i + 1 < channelCount) {
        record += "|";
      }
    }
  } else {
    record += "none";
  }
  return record;
}

String buildFlashRecordPath() {
  time_t now = time(nullptr);
  struct tm timeinfo;
  char path[48];

  if (now > 1700000000 && localtime_r(&now, &timeinfo) != nullptr) {
    snprintf(
      path,
      sizeof(path),
      "/%04d%02d%02d_%02d%02d%02d.txt",
      timeinfo.tm_year + 1900,
      timeinfo.tm_mon + 1,
      timeinfo.tm_mday,
      timeinfo.tm_hour,
      timeinfo.tm_min,
      timeinfo.tm_sec
    );
  } else {
    snprintf(path, sizeof(path), "/sample_%010lu_%010lu.txt", (unsigned long)sampleCounter, (unsigned long)millis());
  }

  return String(path);
}

void appendMeasurementToSd(const String& record) {
  if (!sdReady) {
    return;
  }

  File file = SD.open(DISPLAY_DATA_FILE, FILE_APPEND);
  if (!file) {
    Serial.println("[SD] Open display data file failed.");
    return;
  }

  file.println(record);
  file.close();
  Serial.println("[SD] Measurement appended.");
}

void writeMeasurementToFlash(const String& record) {
  if (!flashReady) {
    return;
  }

  String path = buildFlashRecordPath();
  File file = FFat.open(path.c_str(), FILE_WRITE);
  if (!file) {
    Serial.printf("[FFat] Open flash data file failed: %s\n", path.c_str());
    return;
  }

  file.println(record);
  file.close();
  Serial.printf("[FFat] Measurement written: %s\n", path.c_str());
}

// ★ A8：存储访问的 RAII 锁。
//
// 下面几个函数都有多个提前返回路径，手工配对 storageLock/storageUnlock
// 迟早会漏掉一条 —— 漏一次就是永久死锁。让析构函数去做。
//
// 四任务没起来时 storageLock() 是空操作，所以 logger 模式不受影响。
struct StorageGuard {
  bool held;
  explicit StorageGuard(uint32_t ms = 4000) : held(storageLock(ms)) {}
  ~StorageGuard() { if (held) storageUnlock(); }
};

void writeMeasurementRecord(const String& record) {
  StorageGuard g;                       // ← net 任务可能正在读同一张卡
  if (STORAGE_MODE == 0) {
    appendMeasurementToSd(record);
  } else {
    writeMeasurementToFlash(record);
  }
}

// ★ A1：流式输出历史记录，替代把整个日志文件拼进一个 String。
//
// 【为什么必须改】
// 每条记录约 150 字节，5 分钟一采 → 一天 43 KB、一周 300 KB。
// 而 ESP32-S3 nopsram 可用堆只有 ~300 KB（WiFi 栈还要吃几十 KB）。
// 更阴险的是 String::operator+= 内存不足时【静默失败】——返回被截断的
// 字符串，页面显示不全但不报错；而且几百次「分配-拷贝-释放」会把堆打成碎片。
//
// 改法：调用方给一个 emit 回调，这里读一行发一行，内存占用从
// O(文件大小) 降到 O(单行)。同时只回放最近 MAX_DISPLAY_ROWS 条——
// 仪表盘上翻几千行没有意义，而且传输本身也耗电。
static const size_t MAX_DISPLAY_ROWS = 60;

void streamDisplayStoredData(void (*emit)(const String&)) {
  // 整段发送期间都持锁。发一个页面可能要几秒（分块走 WiFi），
  // 这段时间 storage 任务写不进去 —— 但队列能缓 4 条 × 30s = 2 分钟，
  // 缓冲足够，而正确性不能让。
  StorageGuard g;
  if (!isStorageReady()) {
    emit(String("<li>") + getStorageName() + " storage not ready.</li>");
    return;
  }

  if (STORAGE_MODE != 0) {   // FFat 分支数据量小，沿用整段返回
    String html = getDisplayStoredDataHtml();
    emit(html);
    return;
  }

  File file = SD.open(DISPLAY_DATA_FILE, FILE_READ);
  if (!file) {
    emit("<li>No SD data file.</li>");
    return;
  }

  // 先数总行数，再跳到「倒数 MAX_DISPLAY_ROWS 行」开始发。
  // 只做两遍顺序扫描，不把内容留在内存里。
  size_t total = 0;
  while (file.available()) {
    if (file.readStringUntil('\n').length() > 0) total++;
  }
  size_t skip = total > MAX_DISPLAY_ROWS ? total - MAX_DISPLAY_ROWS : 0;

  file.seek(0);
  size_t idx = 0, sent = 0;
  while (file.available()) {
    String line = file.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) continue;
    if (idx++ < skip) continue;
    emit(String("<li>") + line + "</li>");     // ← 每行独立发，发完即释放
    sent++;
  }
  file.close();

  if (sent == 0) {
    emit("<li>No records yet.</li>");
  } else if (skip > 0) {
    emit(String("<li class='muted'>… showing latest ") + sent +
         " of " + total + " records</li>");
  }
}

String getDisplayStoredDataHtml() {
  StorageGuard g;                       // 递归锁，被上面那个函数嵌套调用也安全
  String html;
  html += "<ul>";

  if (!isStorageReady()) {
    html += "<li>";
    html += getStorageName();
    html += " storage not ready.</li>";
    html += "</ul>";
    return html;
  }

  bool hasLine = false;

  if (STORAGE_MODE == 0) {
    File file = SD.open(DISPLAY_DATA_FILE, FILE_READ);
    if (!file) {
      html += "<li>No SD data file.</li>";
      html += "</ul>";
      return html;
    }

    while (file.available()) {
      String line = file.readStringUntil('\n');
      line.trim();
      if (line.length() == 0) {
        continue;
      }
      hasLine = true;
      html += "<li>";
      html += line;
      html += "</li>";
    }
    file.close();
  } else {
    File root = FFat.open("/");
    if (!root || !root.isDirectory()) {
      html += "<li>No FFat root directory.</li>";
      html += "</ul>";
      return html;
    }

    File entry = root.openNextFile();
    while (entry) {
      if (!entry.isDirectory()) {
        String line = entry.readStringUntil('\n');
        line.trim();
        if (line.length() > 0) {
          hasLine = true;
          html += "<li>";
          html += entry.name();
          html += ": ";
          html += line;
          html += "</li>";
        }
      }
      entry.close();
      entry = root.openNextFile();
    }
    root.close();
  }

  if (!hasLine) {
    html += "<li>No samples stored yet.</li>";
  }

  html += "</ul>";
  return html;
}

// ★ 2026-12-16：把数据文件【原样】流式吐出来，给网页的下载按钮用。
//
// 和 streamDisplayStoredData() 的区别：那个把每行包进 <li> 渲染成 HTML，
// 这个一个字节都不加工 —— 下载下来要能直接喂给解析脚本。
//
// 【整段持锁】StorageGuard 覆盖 open→读完→close 全程。注释见 tasks.h：
// SD 底层是 SPI + FATFS，不是线程安全的，而 storage 任务随时可能在追加写。
// 分两次取锁（先量大小再读）会让文件在两次之间长大，字节数对不上。
//
// 【用分块传输而不是先报 Content-Length】同样是因为文件随时在长。
// 代价是浏览器没有下载进度条，换来的是不会因为长度不符而传坏。
//
// 注：日志是纯 ASCII 文本，所以用 String(buf) 以 NUL 截断是安全的；
// 哪天往里写二进制就必须换成按长度构造。
bool streamDisplayRawData(void (*emit)(const String&)) {
  StorageGuard g;
  if (!isStorageReady() || STORAGE_MODE != 0) {
    return false;                       // FFat 模式是一个样本一个文件，没有单一日志可下
  }
  File f = SD.open(DISPLAY_DATA_FILE, FILE_READ);
  if (!f) {
    return false;
  }
  const size_t CHUNK = 1024;
  char buf[CHUNK + 1];
  size_t total = 0;
  while (f.available()) {
    size_t n = f.readBytes(buf, CHUNK);
    if (n == 0) break;
    buf[n] = '\0';
    emit(String(buf));
    total += n;
    yield();                            // 让 WiFi / 其他任务有机会跑
  }
  f.close();
  Serial.printf("[DOWNLOAD] 已发出 %u 字节 (%s)\n",
                (unsigned)total, DISPLAY_DATA_FILE);
  return true;
}

String getDisplayLatestRecord() {
  // ★ A8 的用户可见收益：优先返回【内存里】刚采到的那条。
  // 改造前这里只能去存储里读上一条已落盘的记录 ——
  // 而常驻模式下根本不采样，所以网页上的"实时数据"其实是上次 logger
  // 模式留下的旧数据。现在采样任务一采完就 publish，不用等写卡。
  String live;
  if (tasksGetLatest(live)) {
    return live;
  }

  StorageGuard g;
  if (!isStorageReady()) {
    return "";
  }

  String latestLine;

  if (STORAGE_MODE == 0) {
    File file = SD.open(DISPLAY_DATA_FILE, FILE_READ);
    if (!file) {
      return "";
    }

    while (file.available()) {
      String line = file.readStringUntil('\n');
      line.trim();
      if (line.length() > 0) {
        latestLine = line;
      }
    }
    file.close();
  } else {
    File root = FFat.open("/");
    if (!root || !root.isDirectory()) {
      return "";
    }

    String latestName;
    File entry = root.openNextFile();
    while (entry) {
      if (!entry.isDirectory()) {
        String name = entry.name();
        if (name > latestName) {
          latestName = name;
          String line = entry.readStringUntil('\n');
          line.trim();
          latestLine = line;
        }
      }
      entry.close();
      entry = root.openNextFile();
    }
    root.close();
  }

  return latestLine;
}

void initializeLoggerPeripherals() {
  Serial.println("[INIT] Powering peripherals before logger initialization...");
  // setPeripheralSwitches(true);
  delay(300);

  dht.setup(sensor1Pin, DHTesp::DHT11);
  Serial.printf("[DHT11] setup done on GPIO %d.\n", sensor1Pin);

  initI2cBus();                       // 必须早于 TMP117 和 AS7343
  spectralReady = initSpectralSensor();
  tmp117Ready = initTmp117();         // 板载、直供，和 AS7343 成败无关
  if (!spectralReady) {
    Serial.println("[AS7343] Spectral sensor unavailable for this cycle.");
  }

  if (STORAGE_MODE == 0) {
    sdReady = initSdCard();
    if (!sdReady) {
      Serial.println("[SD] SD unavailable for this cycle.");
    }
  } else {
    flashReady = initFlashStorage();
    if (!flashReady) {
      Serial.println("[FFat] Flash storage unavailable for this cycle.");
    }
  }

  // ★ 2026-10-30：上电标记行。
  // 卡上是 append 的历史数据，光看记录分不出「这一行是这次启动写的」还是
  // 「上次运行留下的」。排查 AS7343 时正是「线接回去但没复位、读的还是旧状态」
  // 这个形状耗掉了很多时间 —— 标记行让每次上电在数据里留下明确的分界。
  //
  // 【只在真正上电时写】logger 模式每次深睡唤醒都会重跑 setup()，
  // 不加这道判断就是 30 秒一行、一天 2880 行 —— 而记录本身才一小时一条，
  // 标记行反而成了卡上的主要内容，和「少写卡」的意图正好相反。
  if (esp_reset_reason() != ESP_RST_DEEPSLEEP && isStorageReady()) {
    writeMeasurementRecord("2026/10/30 test：");
    Serial.println("[SD] boot marker written.");
  }

  // ★ 2026-12-04：从热停机醒来。
  //
  // 唤醒电平是高，而高 = TMP117 释放了 ALERT = 温度已掉到 TLow(40°C) 以下。
  // 所以只要确认是 ALERT 这个脚把我们叫醒的，就可以恢复正常运行。
  // 用 esp_sleep_get_ext1_wakeup_status() 分辨是 ALERT 还是 modePin —— 两个脚
  // 共用一个 ANY_HIGH 掩码，不分辨就不知道是降温了还是用户要进 display。
  if (thermalHalted) {
    const esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    const bool byAlert = (cause == ESP_SLEEP_WAKEUP_EXT1) &&
                         (esp_sleep_get_ext1_wakeup_status() & (1ULL << (int)alertPin));
    if (byAlert || digitalRead((int)alertPin) == HIGH) {
      // 兜底定时器把我们叫醒、而温度也确实降了，也走这条路 —— 判据仍然
      // 唯一地取自引脚电平，不去比较软件温度（两个判据会互相矛盾）。
      float t = 0.0f;
      bool ok = readTmp117(t);
      thermalHalted = 0;
      digitalWrite(batteryLedPin, LOW);
      Serial.printf("[THERM] 已降温（ALERT 解除），板温 %.2f°C —— 恢复正常运行\n",
                    ok ? t : NAN);
      if (isStorageReady()) {
        writeMeasurementRecord(buildEventRecord("cooled", ok ? t : NAN, getBatteryMv()));
      }
    } else {
      // ★ 2026-12-16（code-review 指出）：这里原来只打印「继续停机」却【不停机】，
      // setup 会继续走完、导轨上电 1.5s、跑完一整轮采样，直到 loop 里的 ALERT
      // 检查才重新停机 —— 日志和控制流不符，正是本项目反复栽的那个形状。
      // 改成就地停机：醒着时间从约 9s 降到约 2s，事件记录照写（6 小时一条
      // 「仍然过热」的心跳，带当时温度，有诊断价值）。
      float t = 0.0f;
      bool ok = readTmp117(t);
      Serial.println("[THERM] 兜底定时器唤醒，仍然过热 —— 就地继续停机");
      enterThermalHalt(ok ? t : NAN, getBatteryMv());   // 不返回
    }
  }
}

void initializeDisplayStorage() {
  Serial.println("[INIT] Powering peripherals before display storage initialization...");
  setPeripheralSwitches(true);
  delay(300);
  if (STORAGE_MODE == 0) {
    sdReady = initSdCard();
  } else {
    flashReady = initFlashStorage();
  }
}

// ====================== SETUP ======================
void setup() {
  Serial.begin(115200);
  delay(300);

  // 必须在任何人读 sampleCounter / msSinceRecord 之前跑：
  // 这两个在 .rtc_noinit 段，断电后是随机值。
  initRtcState();

  pinMode(led, OUTPUT);
  // switch1/2/3Pin 在本板上是 I2C 线和未连接脚，【不配成 OUTPUT】——
  // 配了就会在 Wire.begin() 之前/之后抢走 SCL。理由见 setPeripheralSwitches()。
  pinMode(batteryLedPin, OUTPUT);
  // ★ 2026-10-30：INPUT → INPUT_PULLDOWN。
  // modePin 换到 GPIO12(J8 脚1) 之后【物理上悬空】——板上没有任何上下拉，
  // 而 isDisplayModeRequested() 判的是 digitalRead()==HIGH，悬空脚读数随机，
  // 开机进哪个模式就成了掷硬币。下拉让默认落在 LOW = logger 模式，
  // 和本文件开头对 modePin 的定义一致。
  // 深睡时保持低电平还顺带避免 EXT0(configureWakeSources) 被浮空噪声误唤醒。
  pinMode((int)modePin, INPUT_PULLDOWN);
  // 必须在读 modePin 之前拉高：下面还有 SENSOR_RAIL_SETTLE_MS(1500ms) 的延时，
  // 到 displayModeActive = isDisplayModeRequested() 时电平早已稳定。
  pinMode((int)modeSrcPin, OUTPUT);
  digitalWrite((int)modeSrcPin, HIGH);
  // ALERT 有外部上拉 R24 4.7k，【不要】加片内拉（会形成常通分压支路漏电）。
  pinMode((int)alertPin, INPUT);
  setPeripheralSwitches(false);
  digitalWrite(batteryLedPin, LOW);

  // ★ 2026-10-30：先给传感器那几路上电，再做任何传感器初始化。
  // 顺序反了的话 begin() 会在没电的总线上跑完并"成功"，之后读数恒 0。
  enableSensorRails(true);
  delay(SENSOR_RAIL_SETTLE_MS);

  analogReadResolution(12);
  analogSetPinAttenuation(soilAdcPin, ADC_11db);
  analogSetPinAttenuation(batteryAdcPin, ADC_11db);
  printWakeupReason();

  // Sample modePin (GPIO12) only here to decide which runtime branch should own loop().
  // HIGH means the user wants the local AP/web UI; LOW keeps normal logging.
  displayModeActive = isDisplayModeRequested();

  if (displayModeActive) {
    Serial.println("[MODE] GPIO12 HIGH -> display mode.");
    initializeDisplayStorage();
    displayGatewaySetup();
    logResourceWatermark("display-boot");
    watchdogBegin(30);              // 常驻态：30s 没喂狗说明卡在某个请求里

    // ★ A8：常驻模式才起四任务。起不来就退回原来的单线程 loop()，
    // 功能照旧，只是又变回"要么采样要么服务网页"。
    setPeripheralSwitches(true);
    initializeLoggerPeripherals();   // 采样任务要用的外设，先初始化好
    setPeripheralSwitches(false);
    tasksRunning = tasksBegin();
    return;
  }

  Serial.println("[MODE] GPIO12 LOW -> logger mode.");
  setPeripheralSwitches(true);
  initializeLoggerPeripherals();
  setPeripheralSwitches(false);

  // D6 used as wake/mode switch input
  // If external pull-up/pull-down is provided, INPUT may be used here
  // pinMode(wakePin, PULLDOWN);  // assuming you detect HIGH as trigger

  logResourceWatermark("logger-boot");
  watchdogBegin(60);                // 采样态：一轮含 2.5s 外设等待，留足余量

  Serial.println("\n================================");
  Serial.println("[INFO] Data logger mode enabled.");
}

// ====================== LOOP ======================
void loop() {
  if (displayModeActive) {
    // Display mode stays awake while GPIO12 remains HIGH. When GPIO12 stays LOW
    // for MODE_SWITCH_DELAY_MS, reboot so setup() can switch back to logger mode.
    if (isDisplayModeRequested()) {
      if (modePinLowTiming) {
        Serial.println("[MODE] GPIO12 returned HIGH. Cancel logger switch countdown.");
        modePinLowTiming = false;
      }
      watchdogFeed();
      // ★ A8：任务起来后，HTTP 由 net 任务处理，loop() 不再自己跑
      if (tasksRunning) { tasksIdle(); } else { displayGatewayLoop(); }
      return;
    }

    if (!modePinLowTiming) {
      modePinLowTiming = true;
      modePinLowStartMs = millis();
      Serial.println("[MODE] GPIO12 went LOW. Start logger switch countdown...");
    } else if (millis() - modePinLowStartMs >= MODE_SWITCH_DELAY_MS) {
      restartForModeSwitch("[MODE] GPIO12 stayed LOW long enough. Restarting into logger mode.");
    }

    if (tasksRunning) { tasksIdle(); } else { displayGatewayLoop(); }
    return;
  }

  // ------------- Check D6: if HIGH, enter 'forever-awake' mode -------------
  // if (digitalRead(wakePin) == HIGH) {
  //   if (!forever_awake) {
  //     Serial.println("\n[WAKE PIN TRIGGERED] D6 = HIGH → Forever-awake mode enabled. Device will NEVER sleep anymore!");
  //     forever_awake = true;
  //   }
  // }
  watchdogFeed();
  static unsigned long start_time = millis();
  unsigned long current_time = millis();
  unsigned long elapsed_time = current_time - start_time;

  
  Serial.print("Elapsed time: ");
  Serial.print(elapsed_time / 1000);
  Serial.print("s / ");
  Serial.print(awakeWindowMs() / 1000);
  Serial.println("s");

  // LED blinking
  digitalWrite(led, HIGH);
  delay(300);
  digitalWrite(led, LOW);
  delay(300);

  // -------- If in 'forever-awake' mode, skip deep-sleep ----------
  if (forever_awake) {
    Serial.println("[INFO] Forever-awake mode active. Skipping deep-sleep...");
    delay(1000);
    return;
  }

  // ================== Normal deep-sleep flow ==================
  if (elapsed_time >= awakeWindowMs()) {
    // Allow GPIO12 HIGH to interrupt the logger cycle immediately.
    if (isDisplayModeRequested()) {
      restartForModeSwitch("[MODE] GPIO12 HIGH detected. Restarting into display mode.");
    }

    setPeripheralSwitches(true);
    delay(500);
    initializeLoggerPeripherals();

    // ★ 2026-12-04：电池先量 —— 土壤的欠压判据要用它（VH400 直接吃原始
    // 电池电压，低于 3.5V 读数就跟着供电走了）。顺带：真要停机的话也没必要
    // 再跑完整一轮采样。
    int batteryMv = getBatteryMv();
    if (batteryShouldShutdown(batteryMv)) {
      enterLowBatteryShutdown(batteryMv);   // 不返回，里面会先落一条终局记录
    }
    int soilMv = 0;
    float vwcPct = 0.0f;
    const char* soilQ = readSoilMoisture(soilMv, vwcPct, batteryMv);
    float temperatureC = 0.0f;
    float humidity = 0.0f;
    const char* dhtErr = "OK";
    const char* dhtQ = readDht11(temperatureC, humidity, dhtErr);
    float boardTempC = 0.0f;
    bool tmpOk = readTmp117(boardTempC);
    int spectralCount = readSpectralChannels(spectralChannels, ksfAS7343NumChannels);

    // ★ 2026-12-04：过热停机。【判据唯一地取自 ALERT 引脚电平】。
    //
    // 不拿软件读到的 boardTempC 去比 45°C —— 那会引入第二个判据，而两个判据
    // 可以互相矛盾：软件读到 45.1 而 TMP117 上一次转换（最多 1 秒前）读的是
    // 44.9，此时 ALERT 仍是高；于是我们判"过热"进停机、停机又等高电平、
    // 条件立刻成立 → 醒→睡→醒 忙等死循环，把电池烧光。
    // 让 TMP117 做比较、我们只读一个脚，判据就只有一个。
    // boardTempC 只进记录给人看，不参与判定。
    //
    // 放在这里而不是 setup：等待窗口至少 3 秒 > TMP117 的 1 秒转换周期，
    // 所以冷启动刚写完限值那一瞬间的空档已经过去了。
    if (tmp117Ready && digitalRead((int)alertPin) == LOW) {
      enterThermalHalt(tmpOk ? boardTempC : NAN, batteryMv);   // 不返回
    }

    sampleCounter++;
    Serial.printf("[SAMPLE] Count=%lu，距上次落盘 %lu/%lu ms\n",
                  (unsigned long)sampleCounter,
                  (unsigned long)msSinceRecord, (unsigned long)RECORD_INTERVAL_MS);

    // ★ 2026-12-04：低电压时每轮都落盘。崖从 3.5V 到 2.37V 只用 6 小时，
    // 一小时一条的话整个崖只有 6 个点。阈值依据见 RECORD_DENSE_BELOW_MV。
    const bool dense = (batteryMv < RECORD_DENSE_BELOW_MV);
    // msSinceRecord 用的是【上一轮睡前累加到的值】—— 这一轮的时长要等算出
    // 睡眠时长才知道，在下面进深睡之前才加。
    if (dense || msSinceRecord >= RECORD_INTERVAL_MS) {
      if (isStorageReady()) {
        String record = buildMeasurementRecord(
          soilMv,
          vwcPct,
          soilQ,
          batteryMv,
          temperatureC,
          humidity,
          dhtQ,
          dhtErr,
          spectralChannels,
          spectralCount,
          boardTempC,
          tmpOk
        );
        writeMeasurementRecord(record);
        // ★ 扣减 RECORD_INTERVAL_MS 而不是归零：周期不可能正好整除一小时，
        // 归零会把每次的零头丢掉，累积成系统性偏慢。扣减把余量带到下一轮。
        // dense 模式下可能还没满一小时就落了盘，那就不扣 —— 整点那一条照旧。
        if (msSinceRecord >= RECORD_INTERVAL_MS) {
          msSinceRecord -= RECORD_INTERVAL_MS;
        }
      } else {
        Serial.printf("[%s] Storage unavailable. Measurement not recorded.\n", getStorageName());
        // 卡坏了【不扣减】：下一轮还会再试，不要因为写失败就把这一小时吞掉。
      }
    } else {
      Serial.println("[SAMPLE] 本轮只采样不落盘（未满一小时）");
    }

    logResourceWatermark("post-sample");   // 每轮落一条，跑几天就能看出趋势

    Serial.println("\n================================");
    Serial.println("Logger cycle complete. Entering timed deep sleep...");
    Serial.println("================================\n");

    delay(2000);
    //delay>1s才能给DHT11留出采样时间
    setPeripheralSwitches(false);

    // 导轨断完再算：millis() 到这里才是本轮真实的醒着时长。
    uint32_t awakeMs = millis();
    uint32_t sleepMs = plannedSleepMs(awakeMs);
    const uint32_t cycleMs = awakeMs + sleepMs;
    msSinceRecord += cycleMs;
    // 累计运行秒数：先累毫秒余量再换算，避免整数除法每轮丢掉不足 1 秒的部分。
    uptimeMsRem += cycleMs;
    totalUptimeS += uptimeMsRem / 1000;
    uptimeMsRem %= 1000;
    enterTimedDeepSleep(awakeMs, sleepMs);

    // 2) D6 HIGH wakeup (EXT0)
    //    Note: EXT0 uses RTC IO; GPIO6 is a RTC IO on ESP32-S3 and is usable
    //    second parameter 1 = wake on HIGH, 0 = wake on LOW
    // esp_sleep_enable_ext0_wakeup(GPIO_NUM_6, 1);
    
    // Enter deep-sleep (program 'powers off' here; on wake, starts from setup())
    return;
    
  }

  delay(500);
}
