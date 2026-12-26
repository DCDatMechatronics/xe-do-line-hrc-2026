// ==============================================================================
// Code Do CHUNG KET v6.4 = firmware "nho map" (handoff 25/12, da chay that toi HUST)
//                        + dieu khien go/ve dich + hop den cua v5 + lo trinh DUONG DO.
//  [V6-1] ROUTE_RUN: qua chu HUST theo DUONG DO (thanh tren -> tuong U|S -> day U ->
//         chan phai H -> thanh ngang duoi H -> chan trai H -> xuong Finish). Bam quy dao
//         tinh san bo tron goc, dinh vi = encoder + mat doc sua lech. Khong con cho mat
//         line moi quay. Lac moc -> tu tra ve do line thuong.
//  [V6-2] FINAL_RUN: qua 5 go giam toc o 0.40 m/s, giu huong bang encoder, dung trong o Finish.
//  [V6-3] Vat can dat ngau nhien tren Compa: gioi han toc cho toi khi ne xong, kich som hon.
//  [V6-4] Khoa nhan Dao mau sau tam den; khoa nga ba gia (is_y_fork) sau khi roi to ong;
//         khoa nguong ADC khi chay; bo qua nhanh xuong chu T.
//  [V6-5] HOP DEN: ghi ca luot, giu 5 luot trong Flash. Lay bang LayLog.bat.
//         Chay xong LED nhay rat nhanh = dang luu, sang dung 1 giay = xong, moi tat pin.
//  [V6.4] Vong ne vat can rong hon (cach line 170 mm, qua vat 60 mm moi ve); bam line chat hon (Kp +18%).
//  [V6.3] Sua theo log luot 6, 7 (25/12): ne xong da ve line nhung lai "ne" vat ao lan 2 ngay
//    tren vong tron R218 -> vang ra, lac toi chu HUST.
//    a) Ne xong vat that thi khoa han; tren vong tron khong kich theo ToF.
//    b) Nhan vat can theo do doc (tien 1 mm giam ~1 mm), khong chi so nguong voi nen san.
//  [V6.2] Sua theo log luot 5 (25/12, 19:12): cham vat can Ø30 roi khong ve duoc line.
//    a) Bao xoay 44 do nhung that chi 26 do vi dao banh gay truot -> luon ra em, khong dao banh,
//       va do goc quay bang chinh vach line duoi hang mat.
//    b) Thay vat som hon (ToF 205 thay vi 160 mm), cach vat rong hon, ve line dung huong.
//    c) Kich ne nham thi van con quyen ne lan 2.
//    d) Duong do HUST chiu truot tot hon. Mode 3, 4 nhanh hon.
//  [V6.1] Sua theo log that cua v6 (3 luot, 25/12):
//    a) O rang cuoi xe tuong nen san (ToF ~150 mm) la vat can roi lao khoi line
//       -> chi ne khi chac chan o Compa, nguong ne tu bam theo nen san.
//    b) Hut line o goc rang bi coi la "Mat line" nen chay thang -> cam trong vung banh rang.
//    c) Nen trang 6..14% keo trong tam ve giua -> tru nen truoc khi tinh vi tri line.
//    d) Goc quay encoder lon hon that ~20% -> vet banh hieu dung 187 mm, tu chinh moi luot.
//    Moi kiem bang mo phong (da khop log that) + bien dich, CHUA chay tren xe that.
//  Serial: runs | dump [n] | logclear | final (test go+dich) | bump0.40 | redon | redoff
// ==============================================================================
// ==============================================================================
// Code Do 19/12 (Chung ket SV 19/12) — Dong bo phan cung & day dau noi HaiBui
// ESP32 1000 Hz Cascade PD-PI + Centripetal Velocity Profile + VL53L0X Compa Avoid
// Phan cung: TB6612FNG (STBY noi cung 3.3V), 8 IR canh cong (100x70mm, pitch 12mm,
// wing 84mm lui 18mm, offset 100.5mm), Encoder 4x (D=68mm, W=155.313mm, 408.3 PPR),
// VL53L0X ToF I2C (SDA=GPIO23, SCL=GPIO15 — da bo OLED 0.96),
// BTN_START=GPIO13, BTN_MODE=GPIO12, LED=GPIO2.
// ==============================================================================
// Variant metadata tags parsed by the Web Simulator .ino compiler
#define QUAL_19_12_MODE 1
#define USE_COMPA_ROUTE 1 // 1: Di vong cong Compa R218 | 0: Re trai di loi tat
#define GENERIC_TRACK_MODE 0
#define MAZE_TURN_PREF 1
#define GENERIC_GAP_MAX_MM 95.0f
#define FINISH_STOP_ENABLED 1
#define FINISH_MIN_TRACK_DIST_MM 12000.0f
#define FINISH_BOX_LOST_MM 165.0f
#define BTN_START_HOLD_CALIB 1

#include <Adafruit_VL53L0X.h>
#include <Arduino.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_arduino_version.h>
#include <math.h>
#include <soc/gpio_reg.h>
#include <string.h>

// ==============================================================================
// 1. PINOUT & MECHANICAL CONFIGURATION (1 = Xe thuc te HaiBui, 0 = Mach PCNT cu)
// ==============================================================================
#ifndef USE_REAL_ROBOT_PINOUT
#define USE_REAL_ROBOT_PINOUT 1
#endif

#if !USE_REAL_ROBOT_PINOUT
#include <driver/pcnt.h>
#endif

constexpr uint8_t SENSOR_PINS[8] = {36, 39, 34, 35, 32, 33, 25, 26};
#if USE_REAL_ROBOT_PINOUT
#define ACTIVE_ON_BLACK 0
#define ENABLE_BAT_ADC 0
#if ENABLE_BAT_ADC
#error \
    "PIN_BAT_ADC (GPIO27) xung dot voi PIN_PWMB (GPIO27) khi USE_REAL_ROBOT_PINOUT=1"
#endif
// 1: Da cam cheo ca cum day motor + encoder giua Trai <-> Phai (dao lai bang phan mem)
// 0: Day cam dung chuan goc HaiBui
#define SWAP_LR_MOTOR_AND_ENC 1
#if SWAP_LR_MOTOR_AND_ENC
constexpr uint8_t PIN_AIN1 = 19; // Banh TRAI thuc te (dang cam vao cong B, dao cuc de chay tien)
constexpr uint8_t PIN_AIN2 = 22;
constexpr uint8_t PIN_PWMA = 27;
constexpr uint8_t PIN_BIN1 = 21; // Banh PHAI thuc te (dang cam vao cong A, dao cuc de chay tien)
constexpr uint8_t PIN_BIN2 = 18;
constexpr uint8_t PIN_PWMB = 14;
// STBY noi cung 3.3V tren phan cung HaiBui; TUYET DOI KHONG dung GPIO23 vi la I2C SDA
constexpr int8_t PIN_STBY = -1;
constexpr uint8_t PIN_ENC_L_A = 16; // Encoder banh TRAI thuc te (dang cam vao cong R)
constexpr uint8_t PIN_ENC_L_B = 17;
constexpr uint8_t PIN_ENC_R_A = 4;  // Encoder banh PHAI thuc te (dang cam vao cong L)
constexpr uint8_t PIN_ENC_R_B = 5;
constexpr int8_t ENC_L_SIGN = -1;
constexpr int8_t ENC_R_SIGN = 1;
#else
constexpr uint8_t PIN_AIN1 = 18;
constexpr uint8_t PIN_AIN2 = 21;
constexpr uint8_t PIN_PWMA = 14;
constexpr uint8_t PIN_BIN1 = 22;
constexpr uint8_t PIN_BIN2 = 19;
constexpr uint8_t PIN_PWMB = 27;
// STBY noi cung 3.3V tren phan cung HaiBui; TUYET DOI KHONG dung GPIO23 vi la I2C SDA
constexpr int8_t PIN_STBY = -1;
constexpr uint8_t PIN_ENC_L_A = 4;
constexpr uint8_t PIN_ENC_L_B = 5;
constexpr uint8_t PIN_ENC_R_A = 16;
constexpr uint8_t PIN_ENC_R_B = 17;
constexpr int8_t ENC_L_SIGN = -1;
constexpr int8_t ENC_R_SIGN = 1;
#endif
constexpr uint8_t PIN_BAT_ADC = 27;
constexpr uint8_t PIN_TOF_SDA = 23;
constexpr uint8_t PIN_TOF_SCL = 15;
constexpr uint8_t PIN_BTN_CALIB = 0; // Nut BOOT tren bo ESP32 (nut calib phu)
constexpr uint8_t PIN_BTN_START = 13;
constexpr uint8_t PIN_BTN_MODE = 12; // CANH BAO GPIO12/MTDI (strapping): KHONG
                                     // keo HIGH hoac giu nut khi bat nguon
constexpr int8_t PIN_LED = 2;
constexpr float WHEEL_DIAMETER_MM = 68.0f;
constexpr float ENCODER_PPR_4X = 408.3f;
#else
#define ACTIVE_ON_BLACK 1
#define ENABLE_BAT_ADC 1
constexpr uint8_t PIN_AIN1 = 12;
constexpr uint8_t PIN_AIN2 = 15;
constexpr uint8_t PIN_PWMA = 4;
constexpr uint8_t PIN_BIN1 = 23;
constexpr uint8_t PIN_BIN2 = 2;
constexpr uint8_t PIN_PWMB = 5;
constexpr int8_t PIN_STBY = -1;
constexpr uint8_t PIN_ENC_L_A = 16;
constexpr uint8_t PIN_ENC_L_B = 17;
constexpr uint8_t PIN_ENC_R_A = 18;
constexpr uint8_t PIN_ENC_R_B = 19;
constexpr int8_t ENC_L_SIGN = 1;
constexpr int8_t ENC_R_SIGN = 1;
constexpr uint8_t PIN_BAT_ADC = 27;
constexpr uint8_t PIN_TOF_SDA = 21;
constexpr uint8_t PIN_TOF_SCL = 22;
constexpr uint8_t PIN_BTN_CALIB = 0;
constexpr uint8_t PIN_BTN_START = 13;
constexpr uint8_t PIN_BTN_MODE = 14;
constexpr int8_t PIN_LED =
    -1; // GPIO2 trung PIN_BIN2 tren mach PCNT cu -> tat LED
constexpr float WHEEL_DIAMETER_MM = 65.0f;
constexpr float ENCODER_PPR_4X = 880.0f;
#endif

// Thong so co khi & hinh hoc mach 8 mat canh cong dong bo tu HaiBui_Final
constexpr float WHEEL_TRACK_MM = 155.313f;     // Khoang cach tam 2 banh xe thuc te
constexpr float SENSOR_BAR_LENGTH_MM = 100.5f; // Truc banh -> hang 6 mat truoc S1..S6 (do thuc te)
constexpr float PCB_WIDTH_MM = 100.0f;         // Phu bi ngang PCB canh cong
constexpr float PCB_LENGTH_MM = 70.0f;         // Phu bi doc PCB canh cong
constexpr float ARC_WIDTH_MM = 84.0f;          // Khoang cach tam eye0 <-> eye7 (2 x 42mm)
constexpr float ARC_CURVATURE_MM =
    18.0f; // Do lui doc truc cua eye0, eye7 so voi hang 6 mat truoc (eye1..6)
constexpr float MOUNT_HOLE_PITCH_MM = 20.0f;
constexpr float SENSOR_PITCH_MM = 12.0f; // Buoc mat hang ngang 6 mat truoc
constexpr float WING_EXIT_MASK_DIST_MM =
    ARC_CURVATURE_MM +
    18.0f; // 36 mm: bit eye0/eye7 sau khi hang truoc thoat dao mau
constexpr float WING_CROSS_MASK_DIST_MM =
    ARC_CURVATURE_MM +
    28.0f; // 46 mm: bit eye0/eye7 sau khi hang truoc qua vach ngang
constexpr float MM_PER_PULSE_4X =
    (3.141592653589793f * WHEEL_DIAMETER_MM) / ENCODER_PPR_4X;

constexpr uint32_t CONTROL_FREQ_HZ = 1000;
constexpr float CONTROL_DT_SEC = 1.0f / (float)CONTROL_FREQ_HZ;
constexpr uint32_t UI_FREQ_HZ = 50; // 50 Hz (20ms) dong bo voi VL53L0X continuous(20)
constexpr uint32_t UI_DT_MS = 1000 / UI_FREQ_HZ;

// ==============================================================================
// CAU HINH CAM BIEN KHOANG CACH VL53L0X & TRANH VAT CAN DOAN DUONG COMPA
// ==============================================================================
#define ENABLE_MAP_MEMORY 1 // 1: Nho Map theo moc neo dia hinh (tang toc duong thang + phanh/re som truoc cua)
#define ENABLE_TOF_OBSTACLE_AVOID 1
#define OBSTACLE_ONLY_ON_COMPA 1 // 1: Chi kich hoat tai doan Compa (thi dau) | 0: Test moi cho
#define OBSTACLE_AVOID_DIR 1     // +1: Vong ben PHAI (khuyen nghi, tranh nhanh STOP & khop R218) | -1: Vong TRAI
constexpr int TOF_OFFSET_MM = -20;          // Sai so tinh VL53L0X (chinh lai neu lech so voi thuoc)
constexpr uint16_t TOF_VALID_MIN_MM = 20;
constexpr uint16_t TOF_VALID_MAX_MM = 1800;
constexpr uint32_t TOF_STALE_TIMEOUT_MS = 180;
constexpr int OBSTACLE_SLOW_DIST_MM = 168;     // Duoi 233mm phan xa nen san -> KHONG bi giam toc o dau doan thang Compa!
constexpr int OBSTACLE_TRIGGER_MM = 205;       // Bu sai so tru nho Ø30mm -> tranh som khong cham vat
constexpr int OBSTACLE_INSTANT_TRIG_MM = 125;   // Vat <= 85mm -> kich ne ngay lap tuc (1 mau)
constexpr uint8_t OBSTACLE_CONFIRM_HITS = 2;   // Can 2 mau lien tiep (~40ms) o tam 86..120mm
constexpr uint8_t OBSTACLE_MAX_COUNT = 4;      // Doan Compa co 1 chuong ngai vat Ø30

// Cua so vi tri doan Compa (sau Nga re Y Compa ~865mm -> truoc HUST)
constexpr float COMPA_OBS_MIN_GAP_DIST_MM = 930.0f;
constexpr float COMPA_OBS_MAX_GAP_DIST_MM = 1830.0f;

// Quy dao tranh nhanh dang chu V muot: Xien phai (+45) -> Bo vong -> Xien trai (-54) (~1.2s)
constexpr float TOF_FLOOR_MARGIN_MM = 30.0f; // [V6.1] vat can phai gan hon nen san bay nhieu
constexpr float COMPA_WAIT_V = 0.42f; // [V6-3] toc do Compa khi chua gap vat can
constexpr float OBSTACLE_APPROACH_VEL_MPS = 0.36f; // Toc do ham som truoc khi ne
constexpr float OBSTACLE_TURN_OUT_DEG = 45.0f;     // Goc xien phai tranh vat can (do)
constexpr float OBSTACLE_DIAG_OUT_MM = 235.0f;     // Chay xien phai nhanh len dinh chu V
constexpr float OBSTACLE_DIAG_OUT_VEL_MPS = 0.62f; // Van toc chay xien phai
constexpr float OBSTACLE_ARC_VEL_MPS = 0.32f;      // Van toc tien khi bo vong muot qua dau vat can
constexpr float OBSTACLE_ARC_DIFF_MPS = 0.35f;     // Chenh banh bo vong sang xien trai
constexpr float OBSTACLE_TURN_IN_DEG = 54.0f;      // Goc xien trai cat ve line / vong R218 (do)
constexpr float OBSTACLE_DIAG_IN_VEL_MPS = 0.52f;  // Van toc chay xien trai bat lai line
constexpr float OBSTACLE_PIVOT_OUT_VEL_MPS = -0.06f; // Hơi thu mui khi be xien phai (khong can pha lui rieng)
constexpr float OBSTACLE_PIVOT_OUT_DIFF_MPS = 0.36f;
constexpr float OBSTACLE_PIVOT_LEAD_DEG = 5.0f;    // Ngat xoay som 5 do bu quan tinh banh xe
constexpr float OBSTACLE_SEARCH_MIN_MM = 15.0f;    // Quang duong toi thieu truoc khi cho bat line
constexpr float OBSTACLE_SEARCH_CURVE_MM = 150.0f; // Qua 150mm chua thay line -> be tiep toi -104 do bat R218
constexpr float OBSTACLE_SEARCH_MAX_MM = 560.0f;   // Qua 560mm khong thay line -> E-STOP an toan
constexpr float OBSTACLE_HDG_KP = 0.90f;           // He so giu huong (m/s moi rad lech)

// ==============================================================================
// [V6-2] DOAN CUOI: HUST -> 5 GO GIAM TOC -> FINISH  (toa do Y: 0 = canh tren chu HUST,
// chieu duong = huong xuong Finish, tinh theo TRUC BANH; so lieu tu ban ve chung ket)
// ==============================================================================
constexpr float FR_TOP_GAP_MIN_MM = 3250.0f;  // Canh tren HUST: quang duong sau Mat line
constexpr float FR_TOP_GAP_MAX_MM = 5200.0f;
constexpr float FR_TOP_INV_MIN_MM = 11300.0f; // Du phong: quang duong sau Dao mau
constexpr float FR_TOP_INV_MAX_MM = 13500.0f;
constexpr float FR_TOP_STRAIGHT_MM = 420.0f;  // Chay thang sach bao nhieu thi chot moc
constexpr float FR_ENTER_Y_MM = 790.0f;       // Day chu HUST o 700 -> qua 790 chac chan la doan cuoi
constexpr float FR_BUMP_FIRST_Y_MM = 1500.0f; // Tam go 1 (go cuoi o 1900, buoc 100)
constexpr float FR_BUMP_LAST_Y_MM = 1900.0f;
constexpr float FR_SLOW_Y_MM = 1360.0f;       // Truc banh toi day phai xong ham (bi truoc cach truc ~90)
constexpr float FR_BUMP_EXIT_Y_MM = 1975.0f;  // Banh sau da roi go cuoi
constexpr float FR_LINE_END_Y_MM = 2208.0f;   // Truc banh khi hang mat truoc toi mep Finish
constexpr float FR_STOP_AFTER_LOST_MM = 206.0f; // Het line -> chay them roi dung (xe dai 156 giua o 300)
constexpr float FR_V_BUMP_DEFAULT = 0.46f;    // Toc do qua go. KHONG vuot 0.50 (banh roi mat san)
constexpr float FR_V_AFTER = 0.58f;           // Tu sau go toi vach Finish
constexpr float FR_ACCEL_MPS2 = 2.0f;
constexpr float FR_BRAKE_MPS2 = 2.0f;         // Gia toc ham tren doan cuoi
constexpr float FR_KP_MOTOR = 420.0f;         // PI banh cung hon de leo go khong khung
constexpr float FR_KI_MOTOR = 1500.0f;
constexpr float FR_KPSI_LAMBDA_MM = 110.0f;   // Do dai dap ung bam line tren doan cuoi

// ==============================================================================
// [V6.1] Vet banh HIEU DUNG khi tinh goc quay tu encoder. Do tu log xe that: cua 180 do,
// encoder voi 155.3 mm bao 213..220 do (banh truot khi re) -> phai dung ~187 mm.
// Chi dung cho dinh vi (ne vat, duong do HUST, doan cuoi); bo do line van dung 155.3.
constexpr float GEAR_END_INV_MM = 7440.0f; // [V6.1] het banh rang, tu day moi co "Mat line"
constexpr float YAW_CAL_GAIN = 0.75f;
constexpr uint16_t WHITE_RESIDUAL_TH = 100; // [V6.1] sau khi tru nen, duoi muc nay coi la trang
constexpr float YAW_TRACK_NOM_MM = 187.0f;
static float YAW_TRACK_MM = YAW_TRACK_NOM_MM; // tu chinh moi luot theo 3 cua dau (YawCal)

// [V6-3] NE VAT CAN TREN COMPA
// ==============================================================================
constexpr float CB_ARC_START_MM = 1918.0f; // gapD khi hang mat toi cho tiep xuc R218
constexpr float CB_ARC_R_MM = 215.0f;
constexpr float CB_ARC_LEN_MM = 545.0f;    // 144.7 do
constexpr float CB_TOF_AHEAD_MM = 123.0f;  // truc -> mat ToF (118) + ban kinh tru - bu tinh
constexpr float CB_OFFSET_MM = 170.0f;     // tam xe cach line khi di ngang vat
constexpr float CB_CLEAR_MM = 60.0f;       // qua vat bao nhieu thi bat dau hoi tu ve line
constexpr float CB_LEFT_FROM_MM = 1500.0f; // vat xa hon moc nay thi ne ben trai
constexpr float CB_BLIND_GAP_MM = 1725.0f; // toi day chua thay vat -> vat nam tren cung
constexpr float CB_PIVOT_DEG = 38.0f;
constexpr float CB_OUT_RAD = 0.96f;        // goc xien toi da khi ra / khi ve
constexpr float CB_IN_RAD = 0.80f;
constexpr float CB_LEAD_MM = 90.0f;
constexpr float CB_KPSI_MM = 60.0f;
constexpr float CB_CROSS_MM = 45.0f;        // [V6.4] cat qua cho du kien co vach
constexpr float CB_CROSS_FROM_MM = 200.0f;
constexpr float CB_CROSS_MAX_MM = 170.0f;
constexpr float CB_FORK_CLEAR_MM = 1030.0f;  // gan nga re Y mat doc con thay nhanh re -> khong do goc
constexpr float CB_ROLL_MIN_TOF_MM = 150.0f; // xa hon -> luon em; gan hon -> xoay gap
constexpr float CB_ROLL_KAP = 0.0110f;       // ban kinh ~95 mm, banh trong khong phai dao chieu
constexpr float CB_ROLL_V = 0.45f;
constexpr float CB_KAP_RATE = 0.24f;          // toc do doi do cong (1/mm/s) - tranh truot banh
constexpr float CB_V = 0.62f;
constexpr float CB_JOIN_MM = 170.0f;      // diem nhap: cach cuoi cung bao nhieu
constexpr float CB_JOIN_TURN_MM = 90.0f; // con cach tiep tuyen ra bay nhieu thi bat dau re
constexpr float CB_PREVIEW_MM = 50.0f;
constexpr float CB_ALAT = 3.2f;

// ==============================================================================
// [V6-1] DUONG DO QUA CHU HUST
// ==============================================================================
constexpr float RR_T_TO_US_MM = 1124.0f;       // Than chu T -> tuong U|S tren sa ban (encoder xe do ~1158)
constexpr float RR_T_BRANCH_GAP_MAX_MM = 4100.0f; // Nhanh gap truoc moc nay la chu T
constexpr float RR_US_GAP_MIN_MM = 4560.0f;    // Du phong khi khong thay nhanh chu T
constexpr float RR_V_ENTER = 0.42f;            // Toc do khi vao goc tuong U|S
constexpr float RR_V_LINE = 0.72f;             // Canh thang trong chu HUST
constexpr float RR_V_ARC_BIG = 0.42f;          // Cung bo goc R95
constexpr float RR_V_ARC_SMALL = 0.36f;        // 2 goc chan trai H (canh chi 127 mm)
constexpr float RR_R_BIG = 95.0f;
constexpr float RR_R_SMALL = 60.0f;
constexpr float RR_BRAKE = 2.0f;
constexpr float RR_ACCEL = 2.0f;
constexpr float RR_PREVIEW_S = 0.060f;         // Bu tre dong co (~90 ms do tu log that)
constexpr float RR_SEEK_FROM_MM = 110.0f;  // [V6.2] di qua goc bay nhieu ma chua thay vach thi tim
constexpr float RR_SEEK_MAX_MM = 55.0f;
constexpr float RR_KAP_RATE = 0.25f;      // [V6.2] doi do cong tu tu de banh khong truot
constexpr float RR_LAMBDA_MM = 85.0f;

constexpr uint32_t PWM_FREQ_HZ = 5000;
constexpr uint8_t PWM_RES_BITS = 10;
constexpr int32_t PWM_MAX_DUTY = 1023;
constexpr uint8_t LEDC_CH_LEFT = 0;
constexpr uint8_t LEDC_CH_RIGHT = 1;
constexpr float PWM_SLEW_RATE_MAX = 7500.0f;

// 6 mat giua thang hang buoc 12mm (trong so buoc 1000), 2 mat canh ngoai
// eye0/eye7 cach tam 42mm & lui 18mm -> bu canh tay don => +/-4220
constexpr int32_t SENSOR_WEIGHTS[8] = {-4220, -2500, -1500, -500,
                                       500,   1500,  2500,  4220};
constexpr uint16_t SENSOR_NOISE_TH = 80;
constexpr uint32_t LINE_DETECT_SUM_TH = 180;
constexpr float LINE_LOSS_GAIN = 1.20f;

constexpr float CROSSING_BLANK_DIST_MM = 35.0f;
constexpr float OVERSHOOT_DAMP_DIST_MM = 65.0f;
constexpr float EMERGENCY_STOP_DIST_MM = 500.0f;

// Tuned Cascade Parameters calibrated for real 1.65 m/s robot @ 10V (da giam rung cho xe that)
constexpr float DEFAULT_KP_BASE = 0.00015f;
constexpr float DEFAULT_KP_NONLIN = 0.000006f;
constexpr float DEFAULT_KD_LINE = 0.0000045f; // tau_d ~ 30ms (ban sim 38e-6 qua cao gay rung banh tren ESP32)
constexpr float DEFAULT_ALPHA_EMA_D = 0.06f;  // 1000Hz: tau~16ms loc sach nhieu ADC 12-bit

constexpr float DEFAULT_V_MAX = 0.85f;
constexpr float DEFAULT_V_MIN = 0.34f;
constexpr float DEFAULT_K_CURVE_SPD = 0.00018f;
constexpr float DEFAULT_K_RATE_SPD = 0.00004f;
constexpr float V_CORNER_MAX = 0.44f;
constexpr float V_PIVOT_BASE = 0.14f;
constexpr float V_PIVOT_DIFF = 0.52f;

constexpr float DEFAULT_KP_MOTOR = 90.0f;  // Mem hoa vong van toc banh cho encoder 408 PPR chay em ru
constexpr float DEFAULT_KI_MOTOR = 80.0f;
constexpr float MOTOR_INTEGRAL_LIMIT = 140.0f;

constexpr float MOTOR_DEADZONE_PWM = 110.0f; // Khop log do thuc te COM15: 138/255 (=554/1023) -> 0.98 m/s
constexpr float MOTOR_KV_FF = 450.0f;
constexpr float V_BAT_NOMINAL = 10.0f;
constexpr float V_BAT_MIN_SAFE = 6.5f;
constexpr float V_WHEEL_SAT_MPS = 1.65f;
constexpr uint32_t NVS_MAGIC_SIGNATURE = 0xA55A2034UL;

enum class SpeedMode : uint8_t { CHAM = 0, VUA = 1, NHANH = 2, MAX = 3 };
struct SpeedProfile {
  const char *name;
  float v_min;
  float v_max;
  float kp_base;
  float kd_line;
  float k_curve_spd;
  float a_lat_max;
  float brake_win_mm;
  float straight_release_mm;
  float pwm_slew_max;
  float corner_cap;
  float gap_speed;
  float maze_cap;
  float edge_cap;
  float inv_cap;
  float shortcut_cap;
  float sharp_pivot_diff;
};
constexpr SpeedMode DEFAULT_SPEED_MODE = SpeedMode::CHAM;
static const SpeedProfile SPEED_PROFILES[4] = {
    {"CHAM", 0.34f, 0.85f, 0.00015f, 0.0000045f, 0.00018f, 2.6f, 240.0f, 160.0f,
     9500.0f, 0.48f, 0.72f, 0.54f, 0.44f, 0.75f, 0.48f, 0.56f},
    {"VUA", 0.36f, 1.00f, 0.00022f, 0.0000090f, 0.00032f, 2.6f, 240.0f, 160.0f,
     13000.0f, 0.48f, 0.78f, 0.54f, 0.42f, 0.75f, 0.48f, 0.56f},
    {"NHANH", 0.38f, 1.25f, 0.00026f, 0.0000110f, 0.00040f, 3.6f, 220.0f, 150.0f,
     16000.0f, 0.54f, 0.88f, 0.56f, 0.42f, 0.85f, 0.50f, 0.60f},
    {"MAX", 0.44f, 1.38f, 0.00029f, 0.0000130f, 0.00040f, 5.0f, 180.0f, 130.0f,
     19000.0f, 0.60f, 0.98f, 0.60f, 0.44f, 0.95f, 0.54f, 0.64f},
};

// ==============================================================================
// 2. DATA STRUCTURES
// ==============================================================================
enum class RobotState : uint8_t {
  IDLE = 0,
  CALIBRATING = 1,
  RUNNING = 2,
  CROSSING_BLANK = 3,
  LINE_LOST = 4,
  EMERGENCY_STOP = 5,
  GAP_BRIDGE = 6,
  FINISH_STOP = 7,
  OBSTACLE_AVOID = 8,
  FINAL_RUN = 9, // [V6-2] 5 go giam toc + ve dich
  ROUTE_RUN = 10 // [V6-1] duong do qua chu HUST
};

enum class ObsGateMode : uint8_t {
  OFF = 0,
  COMPA_ONLY = 1,
  ANYWHERE = 2
};

// Khai bao truoc: Arduino IDE tu chen prototype ngay tai day, truoc khi cac kieu nay duoc dinh nghia
struct SensorEstimate;
struct RunLogSample;
struct RunLogHeader;
static inline bool isStoppedState(RobotState st) {
  return st == RobotState::IDLE || st == RobotState::FINISH_STOP ||
         st == RobotState::EMERGENCY_STOP;
}

struct SensorEstimate {
  float line_pos;
  float line_error;
  uint16_t norm_raw[8];
  uint16_t norm_filtered[8];
  uint32_t total_mass;
  uint8_t active_count;
  bool inverted_mode;
  RobotState state_suggestion;
};

struct SensorContext {
  bool overshoot_damped;
  int8_t corner_dir;
  float corner_brake_dist_mm;
  float pre_lost_straight_dist_mm;
  float avg_curve_err;
  float last_valid_err;
  float recent_lost_dist_mm;
  float recent_gap_dist_mm;
  float recent_bump_dist_mm;
  bool lost_was_sharp_corner;
  bool in_maze;
  bool inv_straight_exit;
  float recent_inv_exit_dist_mm;
  bool passed_gap_after_inv;
  float shortcut_punch_dist_mm;
  bool in_bump_zone;
  bool in_finish_approach;
  bool force_straight_gap;
  uint8_t map_zone_id;
  float map_v_cap;
  float map_sprint_boost;
  float map_kp_scale;
  float top_bar_cap; // [V6-1] ham truoc tuong U|S
};

struct ControlInput {
  float line_error;
  float line_pos;
  float v_meas_L;
  float v_meas_R;
  float ds_L;
  float ds_R;
  float ds_step_mm;
  float bat_voltage;
  float dt;
  RobotState fsm_state;
  bool inverted_mode;
  bool obstacle_slow_active;
  float curr_pwm_L;
  float curr_pwm_R;
  SensorContext ctx;
};

struct ControlOutput {
  int16_t pwm_L;
  int16_t pwm_R;
  float v_base_cmd;
  float v_L_cmd;
  float v_R_cmd;
  float eff_slew_rate;
  bool release_corner_brake;
};

struct RobotTelemetry {
  float line_pos;
  float line_error;
  float v_base_cmd;
  float v_L_cmd;
  float v_R_cmd;
  float v_L_meas;
  float v_R_meas;
  float total_dist_mm;
  float bat_voltage;
  int16_t pwm_L;
  int16_t pwm_R;
  uint16_t sensor_norm[8];
  RobotState state;
  SpeedMode speed_mode;
  int16_t tof_dist_mm;
  bool tof_ok;
  uint32_t loop_count;
};

#pragma pack(push, 1)
struct NVS_ConfigPacket {
  uint32_t magic;
  uint16_t adc_min[8];
  uint16_t adc_max[8];
  float kp_base;
  float kp_nonlin;
  float kd_line;
  float kp_motor;
  float ki_motor;
  float v_max;
  float v_min;
  float k_curve_spd;
  uint8_t speed_mode;
  uint8_t reserved[3];
  uint32_t crc;
};
#pragma pack(pop)
static_assert(sizeof(NVS_ConfigPacket) == 76,
              "NVS_ConfigPacket must be 76 bytes");

// ==============================================================================
// 3. SUBSYSTEM CLASSES (DiscretePID, SensorArray, MotorEncoder, Cascade, NVS,
// UI)
// ==============================================================================
class DiscretePID {
public:
  DiscretePID()
      : m_kp(0.0f), m_ki(0.0f), m_kd(0.0f), m_alpha_d(0.25f),
        m_out_min(-1023.0f), m_out_max(1023.0f), m_int_limit(300.0f),
        m_integral(0.0f), m_prev_meas(0.0f), m_filtered_d(0.0f),
        m_first_run(true) {}

  void init(float kp, float ki, float kd, float alpha_d, float out_min,
            float out_max, float int_limit) {
    m_kp = kp;
    m_ki = ki;
    m_kd = kd;
    m_alpha_d = alpha_d;
    m_out_min = out_min;
    m_out_max = out_max;
    m_int_limit = int_limit;
    reset();
  }
  void reset() {
    m_integral = 0;
    m_prev_meas = 0;
    m_filtered_d = 0;
    m_first_run = true;
  }
  void setGains(float kp, float ki, float kd) {
    m_kp = kp;
    m_ki = ki;
    m_kd = kd;
  }
  float getKp() const { return m_kp; }
  float getKi() const { return m_ki; }
  float getIntegral() const { return m_integral; }
  void setIntegral(float val) {
    m_integral = constrain(val, -m_int_limit, m_int_limit);
  }

  float compute(float target, float measured, float dt, float ff = 0.0f,
                float slew_lo = -PWM_MAX_DUTY, float slew_hi = PWM_MAX_DUTY,
                float bat_comp = 1.0f) {
    if (!(dt > 0.0f))
      dt = 0.001f;
    float error = target - measured;
    if (m_first_run) {
      m_prev_meas = measured;
      m_filtered_d = 0.0f;
      m_first_run = false;
    }
    float meas_rate = (measured - m_prev_meas) / dt;
    m_prev_meas = measured;
    float d_raw = -m_kd * meas_rate;
    m_filtered_d = m_alpha_d * d_raw + (1.0f - m_alpha_d) * m_filtered_d;
    float p_term = m_kp * error;
    float u_unsat_scaled = (ff + p_term + m_integral + m_filtered_d) * bat_comp;
    float hi_lim = (slew_hi < m_out_max) ? slew_hi : m_out_max;
    float lo_lim = (slew_lo > m_out_min) ? slew_lo : m_out_min;
    bool sat_hi = (u_unsat_scaled >= m_out_max || u_unsat_scaled >= hi_lim) &&
                  (error > 0.0f);
    bool sat_lo = (u_unsat_scaled <= m_out_min || u_unsat_scaled <= lo_lim) &&
                  (error < 0.0f);
    if (!sat_hi && !sat_lo) {
      m_integral += m_ki * error * dt;
      m_integral = constrain(m_integral, -m_int_limit, m_int_limit);
    }
    return ff + p_term + m_integral + m_filtered_d;
  }

private:
  float m_kp, m_ki, m_kd, m_alpha_d, m_out_min, m_out_max, m_int_limit;
  float m_integral, m_prev_meas, m_filtered_d;
  bool m_first_run;
};

class SensorArray {
public:
  SensorArray()
      : m_hist_idx(0), m_filter_primed(false),
        m_last_valid_err(0.0f), m_lost_line_dist_mm(0.0f),
        m_crossing_blank_dist_mm(0.0f), m_overshoot_dist_mm(0.0f),
        m_corner_dist_mm(0.0f), m_recent_cross_dist_mm(999.0f),
        m_recent_lost_dist_mm(999.0f), m_corner_brake_dist_mm(999.0f),
        m_pre_lost_straight_dist_mm(0.0f), m_recent_gap_dist_mm(999.0f),
        m_recent_bump_dist_mm(999.0f), m_avg_curve_err(0.0f),
        m_overshoot_flag(false), m_inverted_mode(false),
        m_lost_pivot_active(false), m_block_gap_after_cross(false),
        m_corner_dir(0), m_lost_pivot_dir(0), m_inv_enter_ticks(0),
        m_inv_exit_ticks(0), m_recent_inv_exit_dist_mm(999.0f),
        m_current_state(RobotState::RUNNING) {
    resetCalibration();
  }
  void init() {
    for (int i = 0; i < 8; ++i)
      pinMode(SENSOR_PINS[i], INPUT);
    resetCalibration();
    resetFSM();
  }
  void setCalibration(const uint16_t min_vals[8], const uint16_t max_vals[8]) {
    for (int i = 0; i < 8; ++i) {
      m_adc_min[i] = min_vals[i];
      m_adc_max[i] = max_vals[i];
    }
    storeCalibBackup();
  }
  // [V6-4] Luon tra ve bo nguong luc calib, khong phai nguong da troi khi chay
  void getCalibration(uint16_t min_vals[8], uint16_t max_vals[8]) const {
    for (int i = 0; i < 8; ++i) {
      min_vals[i] = m_cal_min[i];
      max_vals[i] = m_cal_max[i];
    }
  }
  void storeCalibBackup() {
    for (int i = 0; i < 8; ++i) {
      m_cal_min[i] = m_adc_min[i];
      m_cal_max[i] = m_adc_max[i];
    }
  }
  void restoreCalibBackup() {
    for (int i = 0; i < 8; ++i) {
      m_adc_min[i] = m_cal_min[i];
      m_adc_max[i] = m_cal_max[i];
    }
  }
  void resetCalibration() {
    for (int i = 0; i < 8; ++i) {
      m_adc_min[i] = 350;
      m_adc_max[i] = 3600;
      m_temporal_history[i][0] = 350;
      m_temporal_history[i][1] = 350;
      m_temporal_history[i][2] = 350;
    }
    m_hist_idx = 0;
    m_filter_primed = false;
    storeCalibBackup();
  }
  void beginManualCalibration() {
    for (int i = 0; i < 8; ++i) {
      m_adc_min[i] = 4095;
      m_adc_max[i] = 0;
      m_temporal_history[i][0] = 350;
      m_temporal_history[i][1] = 350;
      m_temporal_history[i][2] = 350;
    }
    m_hist_idx = 0;
    m_filter_primed = false;
  }
  void finalizeCalibration() {
    for (int i = 0; i < 8; ++i) {
      if (m_adc_max[i] <= m_adc_min[i] || (m_adc_max[i] - m_adc_min[i]) < 150) {
        m_adc_min[i] = 350;
        m_adc_max[i] = 3600;
      }
    }
    storeCalibBackup();
  }
  void resetFSM() {
    restoreCalibBackup();
    m_inv_locked = false;
    m_force_left = false;
    m_top_bar_cap = 9.0f;
    m_last_valid_err = 0.0f;
    m_lost_line_dist_mm = 0.0f;
    m_crossing_blank_dist_mm = 0.0f;
    m_overshoot_dist_mm = 0.0f;
    m_overshoot_flag = false;
    m_corner_dir = 0;
    m_corner_dist_mm = 0.0f;
    m_recent_cross_dist_mm = 999.0f;
    m_recent_lost_dist_mm = 999.0f;
    m_corner_brake_dist_mm = 999.0f;
    m_pre_lost_straight_dist_mm = 0.0f;
    m_recent_gap_dist_mm = 999.0f;
    m_recent_bump_dist_mm = 999.0f;
    m_avg_curve_err = 0.0f;
    m_block_gap_after_cross = false;
    m_lost_pivot_active = false;
    m_lost_pivot_dir = 0;
    m_lost_was_sharp_corner = false;
    m_total_dist_tracked_mm = 0.0f;
    m_in_maze = false;
    m_maze_dist_mm = 0.0f;
    m_maze_clean_straight_mm = 0.0f;
    m_pre_cross_straight_mm = 0.0f;
    m_inverted_mode = false;
    m_inv_enter_ticks = 0;
    m_inv_exit_ticks = 0;
    m_recent_inv_exit_dist_mm = 999.0f;
    m_inv_straight_exit = false;
    m_passed_inv_zone = false;
    m_passed_gap_after_inv = false;
    m_gear_gap_count = 0;
    m_shortcut_branch_lock_mm = 999.0f;
    m_shortcut_punch_dist_mm = 9999.0f;
    m_maze_entry_ticks = 0;
    m_maze_exit_ticks = 0;
    m_maze_exit_cd_mm = 999.0f;
    m_dark_plate_dist_mm = 0.0f;
    m_passed_compa_obs = false;
    m_last_saw_fork = false;
    m_filter_primed = false;
    m_split_cross_resync = false;
    m_current_state = RobotState::RUNNING;
  }
  void sampleCalibrationStep() {
    for (int i = 0; i < 8; ++i) {
      uint16_t raw =
          (uint16_t)(((uint32_t)analogRead(SENSOR_PINS[i]) +
                      (uint32_t)analogRead(SENSOR_PINS[i])) >>
                     1);
      if (raw < m_adc_min[i])
        m_adc_min[i] = raw;
      if (raw > m_adc_max[i])
        m_adc_max[i] = raw;
    }
  }
  void releaseCornerBrake() { m_corner_brake_dist_mm = 999.0f; }
  bool consumeSplitCrossResync() {
    bool v = m_split_cross_resync;
    m_split_cross_resync = false;
    return v;
  }
  bool getInMaze() const { return m_in_maze; }
  uint8_t getLogFlags() const {
    uint8_t f = 0;
    if (m_inverted_mode) f |= 0x01;
    if (m_in_maze) f |= 0x02;
    if (m_passed_inv_zone) f |= 0x04;
    if (m_passed_gap_after_inv) f |= 0x08;
    if (m_corner_dir < 0) f |= 0x10;
    if (m_corner_dir > 0) f |= 0x20;
    if (m_maze_exit_ticks > 0) f |= 0x40;
    if (m_last_saw_fork) f |= 0x80;
    return f;
  }
  float getRecentInvExitDist() const { return m_recent_inv_exit_dist_mm; }
  float getRecentGapDist() const { return m_recent_gap_dist_mm; }
  void setForceLeft(bool v) { m_force_left = v; }
  bool passedInvZone() const { return m_passed_inv_zone; }
  bool passedGapAfterInv() const { return m_passed_gap_after_inv; }
  float getTrackedDist() const { return m_total_dist_tracked_mm; }
  bool onTopBar() const {
    return m_passed_gap_after_inv && m_recent_gap_dist_mm > FR_TOP_GAP_MIN_MM &&
           m_recent_gap_dist_mm < 5000.0f;
  }
  bool passedCompaObs() const { return m_passed_compa_obs; }
  void setGapDist(float v) { m_recent_gap_dist_mm = v; }
  void setTopBarCap(float v) { m_top_bar_cap = v; }
  bool isInCompaObstacleZone() const {
    if (m_inverted_mode || m_in_maze)
      return false;
    if (m_passed_gap_after_inv) {
      return (m_recent_gap_dist_mm >= COMPA_OBS_MIN_GAP_DIST_MM) &&
             (m_recent_gap_dist_mm <= COMPA_OBS_MAX_GAP_DIST_MM);
    }
    // [V6.1] BO cua so du phong theo invD (7400..9600): no mo ngay khi xe con o rang cuoi
    // banh rang, ToF doc nen san ~150 mm -> xe tuong la vat can va lao ra khoi line.
    return false;
  }
  void advanceOdometryOnly(float ds_proj_mm) {
    float ds_pos = (ds_proj_mm > 0.0f) ? ds_proj_mm : 0.0f;
    m_total_dist_tracked_mm += ds_pos;
    m_recent_cross_dist_mm += ds_pos;
    if (!m_inverted_mode)
      m_recent_inv_exit_dist_mm += ds_pos;
    m_recent_lost_dist_mm += ds_pos;
    m_recent_gap_dist_mm += ds_pos;
    m_corner_brake_dist_mm += ds_pos;
    m_recent_bump_dist_mm += ds_pos;
    m_shortcut_branch_lock_mm += ds_pos;
    m_shortcut_punch_dist_mm += ds_pos;
    m_maze_exit_cd_mm += ds_pos;
  }
  bool readLineDetectedRaw(uint8_t &out_active, float &out_pos,
                           bool &out_center_hit, uint16_t out_norm[8]) {
    uint16_t raw_readings[8];
    for (int i = 0; i < 8; ++i)
      raw_readings[i] = analogRead(SENSOR_PINS[i]);
    if (!m_filter_primed) {
      for (int i = 0; i < 8; ++i) {
        m_temporal_history[i][0] = raw_readings[i];
        m_temporal_history[i][1] = raw_readings[i];
        m_temporal_history[i][2] = raw_readings[i];
      }
      m_hist_idx = 0;
      m_filter_primed = true;
    } else {
      m_hist_idx = (m_hist_idx + 1) % 3;
      for (int i = 0; i < 8; ++i)
        m_temporal_history[i][m_hist_idx] = raw_readings[i];
    }
    uint8_t active_eyes = 0;
    uint32_t total_mass = 0;
    int64_t weighted_sum = 0;
    bool center_hit = false;
    for (int i = 0; i < 8; ++i) {
      uint16_t f = medianOf3(m_temporal_history[i][0], m_temporal_history[i][1],
                             m_temporal_history[i][2]);
      int32_t span = (int32_t)m_adc_max[i] - (int32_t)m_adc_min[i];
      int32_t scaled =
          (span > 100)
              ? constrain(((int32_t)(f - m_adc_min[i]) * 1000) / span, 0, 1000)
              : 0;
      int32_t norm =
          (span > 100) ? (ACTIVE_ON_BLACK ? scaled : (1000 - scaled)) : 0;
      uint16_t n_clean = (norm < SENSOR_NOISE_TH) ? 0 : (uint16_t)norm;
      out_norm[i] = n_clean;
      if (n_clean > 300) {
        active_eyes++;
        if (i >= 2 && i <= 5)
          center_hit = true;
      }
      total_mass += n_clean;
      weighted_sum += (int64_t)n_clean * SENSOR_WEIGHTS[i];
    }
    out_active = active_eyes;
    out_center_hit = center_hit;
    if (total_mass >= LINE_DETECT_SUM_TH && active_eyes >= 1) {
      out_pos = (float)weighted_sum / (float)total_mass;
      return true;
    }
    out_pos = 0.0f;
    return false;
  }
  void onObstacleAvoidComplete(float rejoin_pos, bool obs_confirmed = true) {
    m_lost_line_dist_mm = 0.0f;
    m_corner_dir = 0;
    m_corner_dist_mm = 0.0f;
    m_corner_brake_dist_mm = 0.0f; // Ham toc nhe luc moi bat lai line de bam em vao R218
    m_lost_pivot_active = false;
    m_lost_was_sharp_corner = false;
    m_overshoot_flag = false;
    m_block_gap_after_cross = false;
    m_pre_lost_straight_dist_mm = 0.0f;
    m_last_valid_err = rejoin_pos;
    m_avg_curve_err = rejoin_pos;
    if (obs_confirmed)
      m_passed_compa_obs = true;
    m_split_cross_resync = true;
    m_current_state = RobotState::RUNNING;
  }
  void setMapMemoryEnabled(bool en) { m_map_memory_enabled = en; }
  bool isMapMemoryEnabled() const { return m_map_memory_enabled; }
  uint8_t getCurrentMapZone() const {
    uint8_t z = 0;
    float vc = 0.0f, sb = 0.0f, ks = 1.0f;
    computeMapProfile(z, vc, sb, ks);
    return z;
  }
  void computeMapProfile(uint8_t &out_zone, float &out_v_cap,
                         float &out_sprint_boost, float &out_kp_scale) const {
    out_zone = 0;
    out_v_cap = 0.0f;
    out_sprint_boost = 0.0f;
    out_kp_scale = 1.0f;
    if (!m_map_memory_enabled)
      return;

    const float d = m_total_dist_tracked_mm;
    const float invD = m_recent_inv_exit_dist_mm;
    const float gapD = m_recent_gap_dist_mm;

    // Z14: Doan thang sau chu H -> 3 Go giam toc -> O Finish
    if (d >= 16450.0f && !m_passed_gap_after_inv && !m_in_maze) {
      if (d < 16840.0f && m_recent_bump_dist_mm >= 550.0f) {
        out_zone = 14;
        out_sprint_boost = 0.14f;
      } else {
        out_zone = 15;
        out_v_cap = 0.46f;
      }
      return;
    }

    // Z6: Trong 3 luc giac To ong
    if (m_in_maze) {
      out_zone = 6;
      out_v_cap = 0.52f;
      out_kp_scale = 1.15f;
      return;
    }

    // Z1: Tren tam den Dao mau (350mm)
    if (m_inverted_mode || (m_dark_plate_dist_mm >= 25.0f && d < 3500.0f)) {
      out_zone = 1;
      out_v_cap = 0.85f;
      return;
    }

    // Z10..Z13: Neo tu gap cuoi Mat line (gapD = 0 tai d ~ 10093mm)
    if (m_passed_gap_after_inv) {
      if (gapD < 480.0f) {
        out_zone = 10; // Thoat Mat line
        out_v_cap = 0.84f;
      } else if (gapD < 940.0f) {
        out_zone = 10; // Nga tu X (~665mm) & Nga re Y Compa (~865mm)
        out_v_cap = 0.62f;
      } else if (gapD < 1950.0f) {
        out_zone = 11; // [V6-3] vat can o dau cung duoc: di deu, ne xong moi mo toc
        out_v_cap = m_passed_compa_obs ? 0.95f : COMPA_WAIT_V;
      } else if (gapD < 2720.0f && !m_passed_compa_obs) {
        out_zone = 11; // chua gap vat can -> co the nam tren vong R218
        out_v_cap = COMPA_WAIT_V;
        out_kp_scale = 1.12f;
      } else if (gapD < 2780.0f) {
        out_zone = 11; // Cung tron Compa R218 & nhap nhanh
        out_v_cap = 0.78f;
        out_kp_scale = 1.12f;
      } else if (gapD < 4640.0f) {
        out_zone = 12; // Duong thang dai 1.86m tren dinh T-S-U -> SPRINT MANH!
        out_sprint_boost = 0.28f;
      } else {
        out_zone = 13; // Cum 5 cua vuong 90 do cua chu H (4640..6600mm)
        out_v_cap = 0.50f;
        out_kp_scale = 1.22f;
      }
      return;
    }

    // Z2..Z9: Neo tu cua ra Dao mau (invD = 0 tai d ~ 1709mm)
    if (m_passed_inv_zone) {
      if (invD < 190.0f) {
        out_zone = 2;
        out_v_cap = 0.84f;
      } else if (invD < 500.0f) {
        out_zone = 2; // Phanh don cua vuong 90 do trai sau Dao mau (~432mm)
        out_v_cap = 0.44f;
        out_kp_scale = 1.20f;
      } else if (invD < 1400.0f) {
        out_zone = 3; // Cung R175 #2
        out_v_cap = 0.74f;
      } else if (invD < 1880.0f) {
        out_zone = 4; // Doan thang thoang R175 -> To ong -> SPRINT!
        out_sprint_boost = 0.25f;
      } else if (invD < 2450.0f) {
        out_zone = 5; // Phanh don truoc cua T vao To ong (~2158mm)
        out_v_cap = 0.42f;
      } else if (invD >= 3760.0f && invD < 4520.0f) {
        out_zone = 7; // Doan thang thoang thoat To ong -> Banh rang -> SPRINT!
        out_sprint_boost = 0.24f;
      } else if (invD >= 4520.0f && invD < 7560.0f) {
        out_zone = 8; // Vanh rang cua Banh rang (R18..R28mm) -> giu toc on dinh + tang lai!
        out_v_cap = 0.54f;
        out_kp_scale = 1.26f;
      } else if (invD >= 7560.0f) {
        out_zone = 9; // Cung Mat line
        out_v_cap = 0.80f;
      }
      return;
    }

    // Z0: Start -> R175 #1 -> Dao mau (d = 0..1380mm)
    out_zone = 0;
    if (d < 330.0f) {
      out_sprint_boost = 0.15f;
    } else if (d < 1120.0f) {
      out_v_cap = 0.80f;
    } else {
      out_v_cap = 0.78f;
    }
  }
  void fillControlContext(SensorContext &out) const {
    out.overshoot_damped = m_overshoot_flag;
    out.corner_dir = m_corner_dir;
    out.corner_brake_dist_mm = m_corner_brake_dist_mm;
    out.pre_lost_straight_dist_mm = m_pre_lost_straight_dist_mm;
    out.avg_curve_err = m_avg_curve_err;
    out.last_valid_err = m_last_valid_err;
    out.recent_lost_dist_mm = m_recent_lost_dist_mm;
    out.recent_gap_dist_mm = m_recent_gap_dist_mm;
    out.recent_bump_dist_mm = m_recent_bump_dist_mm;
    out.lost_was_sharp_corner = m_lost_was_sharp_corner;
    out.in_maze = m_in_maze;
    out.inv_straight_exit = m_inv_straight_exit;
    out.recent_inv_exit_dist_mm = m_recent_inv_exit_dist_mm;
    out.passed_gap_after_inv = m_passed_gap_after_inv;
    out.shortcut_punch_dist_mm = m_shortcut_punch_dist_mm;
    out.in_bump_zone = isInFinalBumpZone();
    out.in_finish_approach =
        FINISH_STOP_ENABLED &&
        (m_total_dist_tracked_mm >= FINISH_MIN_TRACK_DIST_MM) &&
        (m_pre_lost_straight_dist_mm > 250.0f) &&
        (fabsf(m_last_valid_err) < 700.0f) && (m_corner_dir == 0);
    out.force_straight_gap = out.in_bump_zone || out.in_finish_approach;
    computeMapProfile(out.map_zone_id, out.map_v_cap, out.map_sprint_boost,
                      out.map_kp_scale);
    out.top_bar_cap = m_top_bar_cap;
  }

  bool isInFinalBumpZone() const {
    return !m_in_maze && !m_inverted_mode &&
           (((m_total_dist_tracked_mm > 16450.0f) && !m_passed_gap_after_inv &&
             (m_pre_lost_straight_dist_mm > 180.0f ||
              m_recent_bump_dist_mm < 650.0f)) ||
            (m_total_dist_tracked_mm > 16850.0f));
  }

  static inline uint16_t medianOf3(uint16_t a, uint16_t b, uint16_t c) {
    uint16_t mn = (a < b) ? a : b;
    uint16_t mx = (a > b) ? a : b;
    uint16_t mn2 = (mx < c) ? mx : c;
    return (mn > mn2) ? mn : mn2;
  }

  bool process(float ds_step_mm, float kappa_filt, SensorEstimate &out_est) {
    uint16_t raw_readings[8];
    for (int i = 0; i < 8; ++i)
      raw_readings[i] = analogRead(SENSOR_PINS[i]);
    if (!m_filter_primed) {
      for (int i = 0; i < 8; ++i) {
        m_temporal_history[i][0] = raw_readings[i];
        m_temporal_history[i][1] = raw_readings[i];
        m_temporal_history[i][2] = raw_readings[i];
      }
      m_hist_idx = 0;
      m_filter_primed = true;
    } else {
      m_hist_idx = (m_hist_idx + 1) % 3;
      for (int i = 0; i < 8; ++i)
        m_temporal_history[i][m_hist_idx] = raw_readings[i];
    }
    uint16_t filtered[8];
    uint8_t darkCount = 0, whiteCount = 0, innerWhiteCount = 0,
            innerDarkCount = 0;
    uint8_t frontDarkCount = 0, frontWhiteCount = 0, frontCenterWhiteCount = 0;
    for (int i = 0; i < 8; ++i) {
      filtered[i] =
          medianOf3(m_temporal_history[i][0], m_temporal_history[i][1],
                    m_temporal_history[i][2]);
      // [V6-4] KHONG tu gian adc_min/adc_max khi chay: mui xe nhac len (boc dau, qua go)
      // lam ADC vot ra ngoai dai -> nen trang bi doc thanh "hoi den" o nhieu mat.
      int32_t span = (int32_t)m_adc_max[i] - (int32_t)m_adc_min[i];
      int32_t scaled =
          (span > 100)
              ? constrain(((int32_t)(filtered[i] - m_adc_min[i]) * 1000) / span,
                          0, 1000)
              : 0;
      int32_t norm =
          (span > 100) ? (ACTIVE_ON_BLACK ? scaled : (1000 - scaled)) : 0;
      out_est.norm_raw[i] = norm;
      if (norm > 650)
        darkCount++;
      if (norm < 350)
        whiteCount++;
      if (i >= 1 && i <= 6) {
        if (norm > 650)
          frontDarkCount++;
        if (norm < 350)
          frontWhiteCount++;
        if (norm < 450)
          innerWhiteCount++;
        if (norm > 550)
          innerDarkCount++;
        if (i >= 2 && i <= 5 && norm < 450)
          frontCenterWhiteCount++;
      }
    }

    // Bat-wing (6-front + 2-rear): phat hien vung Dao mau on dinh cho IR that
    // (line trang 18mm co the phu 2-3 mat giua -> cho phep whiteCount <= 3, nguong den 550-600)
    float ds_pos = (ds_step_mm > 0.0f) ? ds_step_mm : 0.0f;
    if (!m_in_maze && (frontDarkCount >= 5 || darkCount >= 6)) {
      m_dark_plate_dist_mm += ds_pos;
    } else if (frontDarkCount <= 3) {
      m_dark_plate_dist_mm = 0.0f;
    }
    // Tam den Dao mau dai 350mm (khong bao gio la nga tu 18mm) -> du phong chot m_passed_inv_zone
    bool solid_dark_plate = (!m_in_maze && m_dark_plate_dist_mm >= 65.0f &&
                             m_total_dist_tracked_mm > 600.0f &&
                             m_total_dist_tracked_mm < 3500.0f);
    bool has_inner_white_gap = (innerWhiteCount >= 1);
    bool inv_left_dark =
        (out_est.norm_raw[0] > 550) || (out_est.norm_raw[1] > 600);
    bool inv_right_dark =
        (out_est.norm_raw[7] > 550) || (out_est.norm_raw[6] > 600);
    bool has_inv_white =
        (frontCenterWhiteCount >= 1) ||
        (m_dark_plate_dist_mm >= 25.0f && innerWhiteCount >= 1);
    bool inv_plate_pattern = inv_left_dark && inv_right_dark &&
                             has_inv_white && darkCount >= 4 &&
                             darkCount <= 7 && whiteCount <= 3;
    bool front_inv_pattern = out_est.norm_raw[1] > 580 &&
                             out_est.norm_raw[6] > 580 &&
                             has_inv_white &&
                             frontDarkCount >= 3 && frontWhiteCount <= 3;
    if (m_current_state == RobotState::CROSSING_BLANK &&
        (solid_dark_plate ||
         (inv_plate_pattern && whiteCount == 1) ||
         (front_inv_pattern && frontWhiteCount == 1))) {
      m_current_state = RobotState::RUNNING;
      m_crossing_blank_dist_mm = CROSSING_BLANK_DIST_MM;
      m_recent_cross_dist_mm = 60.0f;
      m_block_gap_after_cross = false;
    }
    bool in_shortcut_hold =
        m_passed_gap_after_inv && !m_in_maze &&
        ((m_shortcut_branch_lock_mm < 280.0f) ||
         (m_recent_gap_dist_mm > 150.0f &&
          m_recent_gap_dist_mm < (USE_COMPA_ROUTE ? 3100.0f : 1200.0f)));
    bool is_inv_cand = !in_shortcut_hold &&
                       (m_current_state != RobotState::CROSSING_BLANK) &&
                       (m_recent_cross_dist_mm >= 50.0f) && inv_plate_pattern;
    bool front_inv_cand = !in_shortcut_hold && !m_inverted_mode &&
                          (m_current_state != RobotState::CROSSING_BLANK) &&
                          (m_recent_cross_dist_mm >= 50.0f) &&
                          front_inv_pattern && !inv_plate_pattern;
    // [V6-4] Tam Dao mau chi co 1 cho (~1.3..1.7 m tu Start). Qua roi thi khoa han.
    if ((m_passed_inv_zone && !m_inverted_mode &&
         m_recent_inv_exit_dist_mm > 400.0f) ||
        m_total_dist_tracked_mm > 3500.0f)
      m_inv_locked = true;
    if (m_inv_locked) {
      is_inv_cand = false;
      front_inv_cand = false;
      solid_dark_plate = false;
      m_dark_plate_dist_mm = 0.0f;
    }
    if (!m_inverted_mode) {
      if (is_inv_cand) {
        m_inv_exit_ticks = 0;
        if (++m_inv_enter_ticks >= 4) {
          m_inverted_mode = true;
          m_inv_straight_exit = false;
          m_inv_enter_ticks = 0;
        }
      } else {
        m_inv_enter_ticks = 0;
      }
    } else {
      // Hang 6 mat truoc (eye1..6) thoat khoi nen den cung luc -> thoat som
      // inverted_mode sau 3 ticks. BAT BUOC eye1 & eye6 cung trang (<350) de
      // KHONG thoat nham giua tam Dao mau khi line trang 18mm lam sang 3 mat giua!
      bool front_bar_exit =
          (out_est.norm_raw[1] < 350 && out_est.norm_raw[6] < 350 &&
           frontWhiteCount >= 4 && innerDarkCount >= 1);
      bool full_exit =
          (out_est.norm_raw[0] < 350 && out_est.norm_raw[7] < 350 &&
           innerDarkCount >= 1 && whiteCount >= 5) ||
          whiteCount >= 7;
      if (full_exit || front_bar_exit) {
        m_inv_enter_ticks = 0;
        uint8_t need_exit_ticks = front_bar_exit ? 3 : 4;
        if (++m_inv_exit_ticks >= need_exit_ticks) {
          m_inverted_mode = false;
          m_inv_straight_exit = front_bar_exit;
          m_recent_inv_exit_dist_mm = 0.0f;
          m_inv_exit_ticks = 0;
        }
      } else {
        m_inv_exit_ticks = 0;
      }
    }
    out_est.inverted_mode = m_inverted_mode;
    bool trans_hold = (!m_inverted_mode && m_inv_enter_ticks > 0) ||
                      (m_inverted_mode && m_inv_exit_ticks > 0);
    m_total_dist_tracked_mm += ds_pos;
    m_recent_cross_dist_mm += ds_pos;
    if (m_inverted_mode || solid_dark_plate)
      m_recent_inv_exit_dist_mm = 0.0f;
    else
      m_recent_inv_exit_dist_mm += ds_pos;
    m_recent_lost_dist_mm += ds_pos;
    m_recent_gap_dist_mm += ds_pos;
    m_corner_brake_dist_mm += ds_pos;
    m_recent_bump_dist_mm += ds_pos;
    m_shortcut_branch_lock_mm += ds_pos;
    m_shortcut_punch_dist_mm += ds_pos;
    m_maze_exit_cd_mm += ds_pos;
    if (m_in_maze)
      m_maze_dist_mm += ds_pos;
    else
      m_maze_dist_mm = 0.0f;
    if (m_inverted_mode || solid_dark_plate)
      m_passed_inv_zone = true;
    // Keep post-gear state armed through shortcut/compa and HUST
    if (m_passed_gap_after_inv &&
        m_recent_gap_dist_mm >= (USE_COMPA_ROUTE ? 6600.0f : 5800.0f)) {
      m_passed_gap_after_inv = false;
      m_gear_gap_count = 0;
    }

    uint8_t active_eyes = 0, left_count = 0, right_count = 0;
    uint8_t front_active = 0, front_left_count = 0, front_right_count = 0;
    uint32_t total_mass = 0, left_mass = 0, right_mass = 0;
    uint32_t front_total_mass = 0, front_left_mass = 0, front_right_mass = 0;
    uint16_t eye0 = 0, eye1 = 0, eye6 = 0, eye7 = 0;
    int64_t weighted_sum = 0;
    uint32_t inner_line_mass = 0;
    if (!m_inverted_mode && m_inv_straight_exit &&
        m_recent_inv_exit_dist_mm < WING_EXIT_MASK_DIST_MM) {
      for (int k = 1; k <= 6; ++k) {
        if (out_est.norm_raw[k] >= SENSOR_NOISE_TH)
          inner_line_mass += out_est.norm_raw[k];
      }
    }
    bool mask_exit_tips =
        !m_inverted_mode && m_inv_straight_exit &&
        (m_recent_inv_exit_dist_mm < WING_EXIT_MASK_DIST_MM) &&
        (inner_line_mass >= LINE_DETECT_SUM_TH);
    bool mask_cross_wings = !m_inverted_mode && !m_in_maze &&
                            (m_recent_cross_dist_mm < WING_CROSS_MASK_DIST_MM);
    bool use_front_inv_preview = front_inv_cand;

    // [V6.1] Tru nen trang. Log that: nen trang van cho 60..140/1000 o ca 8 mat, keo trong tam
    // ve giua -> vach da ra mat bia (that ~4200) ma chi tinh 1200..2300, xe be lai yeu dan
    // roi hut line o goc rang.
    uint16_t bg = 0;
    if (!m_inverted_mode && !use_front_inv_preview && !solid_dark_plate) {
      uint16_t a = 1000, b = 1000, c = 1000; // 3 mat trang nhat
      for (int i = 0; i < 8; ++i) {
        uint16_t q = out_est.norm_raw[i];
        if (q < a) {
          c = b;
          b = a;
          a = q;
        } else if (q < b) {
          c = b;
          b = q;
        } else if (q < c) {
          c = q;
        }
      }
      bg = (c < 260) ? c : 0;
    }
    for (int i = 0; i < 8; ++i) {
      uint16_t n = (m_inverted_mode || use_front_inv_preview)
                       ? (1000 - out_est.norm_raw[i])
                       : out_est.norm_raw[i];
      if (bg > 0) {
        n = (n > bg) ? (uint16_t)(((uint32_t)(n - bg) * 1000U) / (1000U - bg)) : 0;
        if (n < WHITE_RESIDUAL_TH)
          n = 0;
      }
      if ((mask_exit_tips || mask_cross_wings || use_front_inv_preview) &&
          (i == 0 || i == 7))
        n = 0;
      uint16_t n_clean = (n < SENSOR_NOISE_TH) ? 0 : n;
      out_est.norm_filtered[i] = n_clean;
      if (i == 0)
        eye0 = n_clean;
      if (i == 1)
        eye1 = n_clean;
      if (i == 6)
        eye6 = n_clean;
      if (i == 7)
        eye7 = n_clean;
      if (n_clean > 300) {
        active_eyes++;
        if (i < 4)
          left_count++;
        else
          right_count++;
        if (i >= 1 && i <= 6) {
          front_active++;
          if (i <= 3)
            front_left_count++;
          else
            front_right_count++;
        }
      }
      if (i < 4)
        left_mass += n_clean;
      else
        right_mass += n_clean;
      if (i >= 1 && i <= 6) {
        front_total_mass += n_clean;
        if (i <= 3)
          front_left_mass += n_clean;
        else
          front_right_mass += n_clean;
      }
      total_mass += n_clean;
      weighted_sum += (int64_t)n_clean * SENSOR_WEIGHTS[i];
    }
    out_est.total_mass = total_mass;
    out_est.active_count = active_eyes;

    if (trans_hold) {
      out_est.line_pos = 0;
      out_est.line_error = 0;
      m_lost_line_dist_mm = 0;
      m_corner_dir = 0;
      m_lost_pivot_active = false;
      m_lost_was_sharp_corner = false;
      out_est.state_suggestion = RobotState::RUNNING;
      m_current_state = RobotState::RUNNING;
      return true;
    }

    int32_t mass_diff = (int32_t)left_mass - (int32_t)right_mass;
    int32_t front_mass_diff =
        (int32_t)front_left_mass - (int32_t)front_right_mass;
    bool in_bump_zone = isInFinalBumpZone();
    bool is_bump_strip =
        in_bump_zone && !is_inv_cand && !front_inv_cand && !m_inverted_mode &&
        !m_in_maze &&
        ((front_active >= 4 && front_left_count >= 2 &&
          front_right_count >= 2 && front_left_mass >= 1100 &&
          front_right_mass >= 1100 && abs(front_mass_diff) < 1600) ||
         (eye0 > 300 && eye7 > 300 && abs(mass_diff) < 1800));
    // Re som ngay khi cham vach T cua vao To ong (~2158mm sau Dao mau): KHONG lao qua vach vao LINE_LOST!
    bool is_to_ong_t_entry =
        m_map_memory_enabled && !m_in_maze && (m_maze_entry_ticks == 0) &&
        !is_inv_cand && !front_inv_cand && !m_inverted_mode &&
        !solid_dark_plate && !in_bump_zone &&
        ((m_passed_inv_zone && m_recent_inv_exit_dist_mm >= 1950.0f &&
          m_recent_inv_exit_dist_mm <= 2420.0f) ||
         (!m_passed_inv_zone && m_total_dist_tracked_mm >= 3600.0f &&
          m_total_dist_tracked_mm <= 4150.0f)) &&
        front_active >= 4 && front_left_count >= 2 && front_right_count >= 2 &&
        front_total_mass >= 2600;
    if (is_to_ong_t_entry) {
      m_in_maze = true;
      m_maze_dist_mm = 0.0f;
      m_maze_entry_ticks = 1;
      m_maze_clean_straight_mm = 0.0f;
      m_block_gap_after_cross = false;
      m_current_state = RobotState::RUNNING;
    }
    bool sym_cross = !is_bump_strip && !is_to_ong_t_entry && !is_inv_cand &&
                     !front_inv_cand && !m_inverted_mode && !solid_dark_plate &&
                     !has_inner_white_gap && !m_in_maze && !in_bump_zone &&
                     (m_recent_inv_exit_dist_mm >= 120.0f) &&
                     front_active >= 5 && front_total_mass >= 3400 &&
                     front_left_mass >= 1200 && front_right_mass >= 1200 &&
                     abs(front_mass_diff) < 1200 && eye1 > 300 && eye6 > 300;
    if (sym_cross) {
      if (m_current_state != RobotState::CROSSING_BLANK)
        m_pre_cross_straight_mm = m_pre_lost_straight_dist_mm;
      m_current_state = RobotState::CROSSING_BLANK;
      m_crossing_blank_dist_mm = 0.0f;
      m_recent_cross_dist_mm = 0.0f;
      m_lost_line_dist_mm = 0.0f;
      m_block_gap_after_cross = true;
      m_corner_dir = 0;
      m_maze_clean_straight_mm = 0.0f;
      m_corner_dist_mm = 0.0f;
      m_pre_lost_straight_dist_mm = 0.0f;
    }
    if (m_current_state == RobotState::CROSSING_BLANK) {
      m_crossing_blank_dist_mm += ds_pos;
      if (m_crossing_blank_dist_mm < CROSSING_BLANK_DIST_MM) {
        out_est.line_pos = 0;
        out_est.line_error = 0;
        out_est.state_suggestion = RobotState::CROSSING_BLANK;
        return true;
      }
      m_current_state = RobotState::RUNNING;
    }
    // Giu cua re som 90 do ngay tai vach T dau vao Luc giac 1 (To ong) -> dap thang len canh dung Hex 1 trong ~110ms!
    if (m_maze_entry_ticks > 0) {
      m_maze_entry_ticks++;
      m_lost_line_dist_mm = 0.0f;
      m_maze_clean_straight_mm = 0.0f;
      float raw_pos = (total_mass >= LINE_DETECT_SUM_TH)
                          ? ((float)weighted_sum / (float)total_mass)
                          : ((float)MAZE_TURN_PREF * 3600.0f);
      bool caught_hex1 =
          (m_maze_entry_ticks >= 75) && (total_mass >= LINE_DETECT_SUM_TH) &&
          (active_eyes >= 1 && active_eyes <= 3) &&
          ((MAZE_TURN_PREF > 0)
               ? (raw_pos >= -600.0f && raw_pos <= 2000.0f && eye0 < 300)
               : (raw_pos <= 600.0f && raw_pos >= -2000.0f && eye7 < 300));
      if (caught_hex1 || m_maze_entry_ticks >= 240) {
        m_maze_entry_ticks = 0;
        m_corner_dir = 0;
        m_split_cross_resync = true;
      } else {
        float hold_pos = (float)MAZE_TURN_PREF * 3600.0f;
        out_est.line_pos = hold_pos;
        out_est.line_error = hold_pos;
        m_last_valid_err = hold_pos;
        m_corner_dir = MAZE_TURN_PREF;
        out_est.state_suggestion = RobotState::RUNNING;
        m_current_state = RobotState::RUNNING;
        return true;
      }
    }
    // Giu cua re 90 do thoat luc giac 3 (duoc kich DUY NHAT khi right_corner_hit >= 4 mat & invDist > 2500mm):
    // Bo qua vach dung ben trai (01100000) trong 110ms dau va khoang trang tam thoi, nha ngay khi bat line thoat o giua!
    if (m_maze_exit_ticks > 0) {
      m_maze_exit_ticks++;
      m_lost_line_dist_mm = 0.0f;
      m_maze_clean_straight_mm = 0.0f;
      float raw_pos = (total_mass >= LINE_DETECT_SUM_TH)
                          ? ((float)weighted_sum / (float)total_mass)
                          : ((float)MAZE_TURN_PREF * 3600.0f);
      bool caught_exit = (m_maze_exit_ticks >= 110) &&
                         (total_mass >= LINE_DETECT_SUM_TH) &&
                         (active_eyes >= 1 && active_eyes <= 3) &&
                         ((MAZE_TURN_PREF > 0)
                              ? (raw_pos >= -400.0f && raw_pos <= 1600.0f && eye0 < 300)
                              : (raw_pos <= 400.0f && raw_pos >= -1600.0f && eye7 < 300));
      if (caught_exit || m_maze_exit_ticks >= 290) {
        m_maze_exit_ticks = 0;
        m_maze_exit_cd_mm = 0.0f;
        m_in_maze = false; // Da ngoat xong ra khoi cua luc giac 3 -> tat m_in_maze ngay de qua banh rang & cau noi Mat line!
        m_maze_clean_straight_mm = 0.0f;
        m_corner_dir = 0;
        m_split_cross_resync = true;
      } else {
        float hold_pos = (float)MAZE_TURN_PREF * 3600.0f;
        out_est.line_pos = hold_pos;
        out_est.line_error = hold_pos;
        m_last_valid_err = hold_pos;
        m_corner_dir = MAZE_TURN_PREF;
        out_est.state_suggestion = RobotState::RUNNING;
        m_current_state = RobotState::RUNNING;
        return true;
      }
    }
    if (total_mass < LINE_DETECT_SUM_TH || active_eyes == 0) {
      m_lost_line_dist_mm += ds_pos;
      if (FINISH_STOP_ENABLED &&
          m_total_dist_tracked_mm >= FINISH_MIN_TRACK_DIST_MM &&
          m_pre_lost_straight_dist_mm > 250.0f &&
          fabsf(m_last_valid_err) < 700.0f && m_corner_dir == 0 &&
          m_lost_line_dist_mm >= FINISH_BOX_LOST_MM) {
        out_est.state_suggestion = RobotState::FINISH_STOP;
        m_current_state = RobotState::FINISH_STOP;
        return false;
      }
      if (m_lost_line_dist_mm > EMERGENCY_STOP_DIST_MM) {
        out_est.state_suggestion = RobotState::EMERGENCY_STOP;
        m_current_state = RobotState::EMERGENCY_STOP;
        return false;
      }
      // On Vong Loai SV, HUST starts ~2220mm (shortcut) or ~3000mm (compa R218) after mat_line gaps
      bool in_post_shortcut_hust =
          m_passed_gap_after_inv &&
          m_recent_gap_dist_mm >= (USE_COMPA_ROUTE ? 2950.0f : 2150.0f);
      bool is_straight_roll_gap = m_pre_lost_straight_dist_mm > 250.0f &&
                                  fabsf(m_last_valid_err) < 700.0f;
      bool allow_mid_gap =
          !m_in_maze && (is_straight_roll_gap || !in_post_shortcut_hust);
      float gap_cap = is_straight_roll_gap ? 230.0f : GENERIC_GAP_MAX_MM;
      float max_edge_weight =
          (float)((abs(SENSOR_WEIGHTS[0]) > abs(SENSOR_WEIGHTS[7]))
                      ? abs(SENSOR_WEIGHTS[0])
                      : abs(SENSOR_WEIGHTS[7]));
      float err_gap_lim =
          (m_recent_gap_dist_mm < 220.0f)
              ? (max_edge_weight * 1.05f > 3200.0f ? max_edge_weight * 1.05f
                                                   : 3200.0f)
              : 1200.0f;
      if (m_force_left)
        allow_mid_gap = false;
      // [V6.1] Banh rang KHONG co vach dut: hut line o goc rang thi phai xoay tim lai ngay,
      // khong duoc lao thang nhu "Mat line". Vach dut that dau tien (5 luot log): invD >= 7593.
      if (m_passed_inv_zone && !m_passed_gap_after_inv && !m_in_maze &&
          m_recent_inv_exit_dist_mm > 4600.0f &&
          (m_recent_inv_exit_dist_mm < GEAR_END_INV_MM ||
           (m_recent_inv_exit_dist_mm < GEAR_END_INV_MM + 110.0f &&
            fabsf(m_last_valid_err) > 700.0f)))
        allow_mid_gap = false;
      bool is_bump_bounce =
          in_bump_zone && (m_lost_line_dist_mm < 130.0f);
      if ((is_bump_bounce ||
           (allow_mid_gap && !m_block_gap_after_cross &&
            !m_lost_pivot_active && m_corner_dir == 0 &&
            fabsf(m_last_valid_err) < err_gap_lim &&
            m_lost_line_dist_mm < gap_cap))) {
        if (!is_bump_bounce) {
          if (m_passed_inv_zone && m_recent_inv_exit_dist_mm > 6200.0f &&
              m_recent_gap_dist_mm > 45.0f) {
            if (m_recent_gap_dist_mm < 260.0f) {
              if (m_gear_gap_count < 255)
                m_gear_gap_count++;
            } else {
              m_gear_gap_count = 1;
            }
            if (m_gear_gap_count >= 2)
              m_passed_gap_after_inv = true;
          }
          m_recent_gap_dist_mm = 0.0f;
        }
        out_est.line_pos = 0;
        out_est.line_error = 0;
        out_est.state_suggestion = RobotState::GAP_BRIDGE;
        return true;
      }
      m_overshoot_flag = true;
      m_overshoot_dist_mm = 0.0f;
      m_recent_lost_dist_mm = 0.0f;
      m_corner_brake_dist_mm = 0.0f;
      m_maze_clean_straight_mm = 0.0f;
      if (!m_lost_pivot_active) {
        // Nga ba T cut duy nhat tren san la dau vao To ong (~3850mm); cam kich hoat nham o Go giam toc (>7000mm)!
        bool hit_dead_end_t = m_block_gap_after_cross &&
                              (m_pre_cross_straight_mm > 120.0f) &&
                              (m_total_dist_tracked_mm < 7000.0f);
        if (hit_dead_end_t) {
          if (!m_in_maze)
            m_maze_dist_mm = 0.0f;
          m_in_maze = true;
        }
        m_lost_was_sharp_corner =
            (m_corner_dir != 0) || hit_dead_end_t || m_in_maze;
        m_pre_lost_straight_dist_mm = 0.0f;
        m_lost_pivot_active = true;
        m_lost_pivot_dir =
            hit_dead_end_t
                ? MAZE_TURN_PREF
                : ((m_corner_dir != 0) ? m_corner_dir
                                       : ((m_last_valid_err >= 0.0f) ? 1 : -1));
        if (m_force_left)
          m_lost_pivot_dir = -1;
        if (m_force_left)
          m_lost_was_sharp_corner = true;
      }
      float lost_val = (float)m_lost_pivot_dir * max_edge_weight * LINE_LOSS_GAIN;
      out_est.line_pos = lost_val;
      out_est.line_error = lost_val;
      out_est.state_suggestion = RobotState::LINE_LOST;
      m_current_state = RobotState::LINE_LOST;
      return false;
    }

    m_lost_line_dist_mm = 0.0f;
    m_lost_pivot_active = false;
    m_lost_was_sharp_corner = false;
    m_block_gap_after_cross = false;
    float pos =
        is_bump_strip ? 0.0f : ((float)weighted_sum / (float)total_mass);
    bool saw_fork = false;
    if (is_bump_strip) {
      m_recent_bump_dist_mm = 0.0f;
      m_corner_dir = 0;
      m_split_cross_resync = true;
    } else if (!m_inverted_mode && !is_inv_cand && !front_inv_cand) {
      int num_clusters = 0;
      float min_c = 1e9f, max_c = -1e9f, min_abs = 1e9f;
      float best_pos = pos, best_dist = 1e9f;
      float ref_pos = m_last_valid_err;
      int ci = 0;
      while (ci < 8) {
        if (out_est.norm_filtered[ci] >= 300) {
          num_clusters++;
          int32_t cm = 0;
          int64_t cw = 0;
          while (ci < 8 && out_est.norm_filtered[ci] >= 200) {
            cm += out_est.norm_filtered[ci];
            cw += (int64_t)out_est.norm_filtered[ci] * SENSOR_WEIGHTS[ci];
            ci++;
          }
          if (cm > 0) {
            float cp0 = (float)cw / (float)cm;
            if (cp0 < min_c)
              min_c = cp0;
            if (cp0 > max_c)
              max_c = cp0;
            if (fabsf(cp0) < min_abs)
              min_abs = fabsf(cp0);
            float dd = fabsf(cp0 - ref_pos);
            if (dd < best_dist) {
              best_dist = dd;
              best_pos = cp0;
            }
          }
        } else {
          ci++;
        }
      }
      if (num_clusters >= 2) {
        saw_fork = true;
        // Block gear X-crossing on both long hex3 (~3740-4177mm) and shorter hex3 (~3107+505mm) paths
        bool in_pre_gear_approach =
            m_passed_inv_zone && !m_passed_gap_after_inv &&
            ((m_recent_inv_exit_dist_mm > 3850.0f) ||
             (!m_in_maze && m_recent_inv_exit_dist_mm > 3300.0f &&
              m_pre_lost_straight_dist_mm > 280.0f));
        bool in_post_gear_fork_zone =
            m_passed_gap_after_inv && !m_in_maze &&
            (m_recent_gap_dist_mm > 150.0f) &&
            (m_recent_gap_dist_mm < (USE_COMPA_ROUTE ? 3100.0f : 1200.0f));
#if USE_COMPA_ROUTE
        // Moc ban do thuc te tu log (neo tu gap cuoi Mat line = 0mm):
        // 1) Nga tu X cat duong vao Banh rang (~580..720mm):
        //    - Luc vao (10111100): bo nhanh ngang tu xa ben trai (min_c < -2600), giu nhanh giua (max_c)
        //    - Luc thoat (00110110 / 01100111): nhanh len Compa la ben TRAI (min_c ~ -1000),
        //      nhanh ben PHAI (max_c > +1200) la quay lai Banh rang -> BAT BUOC chon min_c!
        // 2) Nga re Y Loi tat / Compa (~865mm), cua thoat R218 & nhap ve HUST (> 780mm):
        //    Nhanh di Compa / HUST luon nam ben PHAI (max_c)!
        bool in_post_gap_x_zone = in_post_gear_fork_zone &&
                                  (m_recent_gap_dist_mm >= 480.0f) &&
                                  (m_recent_gap_dist_mm <= 775.0f);
        bool is_x_enter_keep_center = in_post_gap_x_zone &&
                                      (min_c < -2600.0f) &&
                                      (fabsf(max_c) < 1200.0f);
        bool is_x_exit_keep_compa = in_post_gap_x_zone && (max_c > 1200.0f) &&
                                    (min_c > -2600.0f) && (min_c < 400.0f);
        bool is_compa_keep_right =
            in_post_gear_fork_zone && (m_recent_gap_dist_mm > 780.0f) &&
            (min_c < -450.0f) && (max_c > -450.0f) && (max_c <= 2600.0f);
        bool is_left_shortcut_fork = false;
        bool keep_shortcut_left = false;
#else
        bool is_x_enter_keep_center = false;
        bool is_x_exit_keep_compa = false;
        bool is_compa_keep_right = false;
        bool is_left_shortcut_fork =
            in_post_gear_fork_zone && (min_c < -750.0f) &&
            (min_c >= -2900.0f) && (max_c > -250.0f) &&
            ((max_c - min_c) >= 1400.0f) && ((max_c - min_c) <= 4100.0f);
        bool keep_shortcut_left =
            m_passed_gap_after_inv && !m_in_maze &&
            (m_shortcut_branch_lock_mm < 280.0f) && (min_c < -400.0f);
#endif
        // [V6-4] To ong chi co truoc banh rang: sau do moi "nga ba doi xung" deu la gia
        bool is_y_fork = !m_passed_gap_after_inv &&
                         m_total_dist_tracked_mm < 7000.0f &&
                         !in_pre_gear_approach && !in_post_gear_fork_zone &&
                         !keep_shortcut_left && (min_c < -850.0f) &&
                         (max_c > 850.0f) && (min_abs > 1250.0f) &&
                         (m_recent_lost_dist_mm > 100.0f) &&
                         (m_recent_inv_exit_dist_mm > 120.0f);
        if (is_y_fork) {
          if (!m_in_maze)
            m_maze_dist_mm = 0.0f;
          m_in_maze = true;
        }
        if (in_bump_zone) {
          pos = 0.0f; // Khong bi lech boi 2 canh ngoai (10000001) khi cat vien o Finish!
        } else if (is_x_enter_keep_center) {
          pos = max_c;
        } else if (is_x_exit_keep_compa) {
          pos = min_c;
        } else if (is_compa_keep_right) {
          pos = max_c;
        } else if (is_left_shortcut_fork || keep_shortcut_left) {
          if (is_left_shortcut_fork && m_shortcut_branch_lock_mm >= 280.0f) {
            m_shortcut_branch_lock_mm = 0.0f;
            m_shortcut_punch_dist_mm = 0.0f;
          }
          pos = min_c;
        } else if (m_in_maze) {
          m_maze_clean_straight_mm = 0.0f;
          pos = (MAZE_TURN_PREF > 0) ? max_c : min_c;
        } else {
          pos = best_pos;
        }
        m_corner_dir = 0;
        m_split_cross_resync = true;
      }
    }
    bool top_branch = onTopBar() && left_count >= 3 && eye6 < 300 && eye7 < 300 &&
                      (out_est.norm_filtered[3] > 300 || out_est.norm_filtered[4] > 300);
    if (top_branch)
      pos = 0.6f * m_last_valid_err; // [V6-1] nhanh re xuong: giu huong thang
    out_est.line_pos = pos;
    out_est.line_error = pos;
    m_last_saw_fork = saw_fork;
    m_last_valid_err = pos;
    m_avg_curve_err = 0.94f * m_avg_curve_err + 0.06f * pos;
    m_pre_lost_straight_dist_mm += ds_pos;
    out_est.state_suggestion = RobotState::RUNNING;
    m_current_state = RobotState::RUNNING;

    bool left_corner_hit =
        (front_active >= 4 && front_left_count >= 3 && eye1 > 350 &&
         eye6 < 200 && front_mass_diff >= 1400) ||
        (active_eyes >= 4 && left_count >= 3 && eye0 > 350 && eye7 < 200 &&
         mass_diff >= 1400);
    bool right_corner_hit =
        (front_active >= 4 && front_right_count >= 3 && eye6 > 350 &&
         eye1 < 200 && (-front_mass_diff) >= 1400) ||
        (active_eyes >= 4 && right_count >= 3 && eye7 > 350 && eye0 < 200 &&
         (-mass_diff) >= 1400);
    if (top_branch) {
      m_corner_dir = 0;
    } else if (m_force_left && (left_corner_hit || right_corner_hit)) {
      m_corner_dir = -1; // [V6-1] chu T cuoi: chi duoc re trai xuong Finish
      m_corner_dist_mm = 0.0f;
      m_corner_brake_dist_mm = 0.0f;
    } else if (is_bump_strip || front_inv_cand) {
      m_corner_dir = 0;
    } else if (left_corner_hit) {
      m_corner_dir = -1;
      m_corner_dist_mm = 0.0f;
      m_corner_brake_dist_mm = 0.0f;
    } else if (right_corner_hit) {
      m_corner_dir = 1;
      m_corner_dist_mm = 0.0f;
      m_corner_brake_dist_mm = 0.0f;
    } else if (m_corner_dir != 0) {
      m_corner_dist_mm += ds_pos;
      if (m_corner_dist_mm > 95.0f ||
          (active_eyes <= 2 && pos * (float)m_corner_dir < -1800.0f)) {
        m_corner_dir = 0;
      } else if (active_eyes <= 2 && fabsf(pos) < 1250.0f &&
                 m_corner_dist_mm > 40.0f) {
        m_corner_dir = 0;
      } else if (active_eyes <= 3 && fabsf(pos) < 600.0f &&
                 m_corner_dist_mm > 40.0f) {
        m_corner_dir = 0;
      }
    }
    // Xac nhan tu log run4 (Mode 0) & run5 (Mode 1):
    // Dung quang duong trong To ong m_maze_dist_mm (dem tu 0 luc vao Hex 1) de khong bi lech do vot lo R175:
    // - Nga re Hex 2/3: m_maze_dist_mm ~ 971..1053mm
    // - Cua thoat Hex 3: m_maze_dist_mm ~ 1479..1560mm -> khoa trong [1300, 1950]mm!
    bool maze_right_exit =
        (eye0 < 250 && eye1 < 250) &&
        ((front_right_count >= 3 && eye6 > 300) ||
         (right_count >= 3 && eye7 > 300));
    bool maze_left_exit =
        (eye7 < 250 && eye6 < 250) &&
        ((front_left_count >= 3 && eye1 > 300) ||
         (left_count >= 3 && eye0 > 300));
    bool maze_fork_exit = saw_fork && ((MAZE_TURN_PREF > 0) ? (pos >= 3000.0f) : (pos <= -3000.0f));
    bool hex3_inv_dist_ok = m_passed_inv_zone
                                ? ((m_recent_inv_exit_dist_mm > 3200.0f) &&
                                   (m_recent_inv_exit_dist_mm < 4300.0f))
                                : ((m_total_dist_tracked_mm > 4700.0f) &&
                                   (m_total_dist_tracked_mm < 6200.0f));
    if (m_in_maze && hex3_inv_dist_ok &&
        (m_maze_dist_mm > 1300.0f) && (m_maze_dist_mm < 1950.0f) &&
        (m_recent_lost_dist_mm > 150.0f) && (m_maze_exit_cd_mm > 300.0f) &&
        !is_bump_strip && !is_inv_cand && !front_inv_cand && !m_inverted_mode &&
        (((MAZE_TURN_PREF > 0) && (right_corner_hit || maze_right_exit)) ||
         ((MAZE_TURN_PREF < 0) && (left_corner_hit || maze_left_exit)) ||
         maze_fork_exit)) {
      m_maze_exit_ticks = 1;
      m_maze_clean_straight_mm = 0.0f;
      float exit_bias = (float)MAZE_TURN_PREF * 3600.0f;
      pos = exit_bias;
      out_est.line_pos = pos;
      out_est.line_error = pos;
      m_last_valid_err = pos;
      m_split_cross_resync = true;
    }
    if (m_in_maze) {
      // Moi canh luc giac dai ~231mm -> chi tat m_in_maze khi bam thang sach > 300mm (cho phep <=3 mat 00011100)
      if (!saw_fork && m_corner_dir == 0 && active_eyes <= 3 &&
          fabsf(pos) < 900.0f) {
        m_maze_clean_straight_mm += ds_pos;
        if (m_maze_clean_straight_mm > 300.0f)
          m_in_maze = false;
      } else {
        m_maze_clean_straight_mm = 0.0f;
      }
    }
    if (m_overshoot_flag) {
      m_overshoot_dist_mm += ds_pos;
      if (m_overshoot_dist_mm >= OVERSHOOT_DAMP_DIST_MM || fabsf(pos) < 700.0f)
        m_overshoot_flag = false;
    }
    return true;
  }

private:
  uint16_t m_adc_min[8], m_adc_max[8], m_temporal_history[8][3];
  uint16_t m_cal_min[8] = {0}, m_cal_max[8] = {0};
  bool m_inv_locked = false, m_force_left = false;
  float m_top_bar_cap = 9.0f;
  uint8_t m_hist_idx;
  bool m_filter_primed;
  float m_last_valid_err, m_lost_line_dist_mm,
      m_crossing_blank_dist_mm, m_overshoot_dist_mm;
  float m_corner_dist_mm, m_recent_cross_dist_mm, m_recent_lost_dist_mm,
      m_corner_brake_dist_mm;
  float m_pre_lost_straight_dist_mm, m_recent_gap_dist_mm,
      m_recent_bump_dist_mm, m_avg_curve_err;
  bool m_overshoot_flag, m_inverted_mode, m_lost_pivot_active,
      m_block_gap_after_cross,
      m_split_cross_resync = false, m_lost_was_sharp_corner = false,
      m_in_maze = false, m_inv_straight_exit = false,
      m_passed_inv_zone = false, m_passed_gap_after_inv = false,
      m_passed_compa_obs = false, m_last_saw_fork = false,
      m_map_memory_enabled = (ENABLE_MAP_MEMORY != 0);
  float m_total_dist_tracked_mm = 0.0f, m_maze_dist_mm = 0.0f,
        m_maze_clean_straight_mm = 0.0f,
        m_pre_cross_straight_mm = 0.0f, m_shortcut_branch_lock_mm = 999.0f,
        m_shortcut_punch_dist_mm = 9999.0f, m_maze_exit_cd_mm = 999.0f,
        m_dark_plate_dist_mm = 0.0f;
  uint16_t m_maze_entry_ticks = 0, m_maze_exit_ticks = 0;
  int8_t m_corner_dir, m_lost_pivot_dir;
  uint8_t m_inv_enter_ticks, m_inv_exit_ticks, m_gear_gap_count = 0;
  float m_recent_inv_exit_dist_mm;
  RobotState m_current_state;
};

#if USE_REAL_ROBOT_PINOUT
static_assert(PIN_ENC_L_A < 32 && PIN_ENC_L_B < 32 && PIN_ENC_R_A < 32 &&
                  PIN_ENC_R_B < 32,
              "QEM GPIO_IN_REG requires pins < 32");
static volatile int32_t s_qem_cnt_L = 0, s_qem_cnt_R = 0;
static volatile uint8_t s_qem_state_L = 0, s_qem_state_R = 0;
static portMUX_TYPE s_qem_mux = portMUX_INITIALIZER_UNLOCKED;
DRAM_ATTR static const int8_t QEM_LUT[16] = {0,  -1, 1, 0, 1, 0, 0,  -1,
                                             -1, 0,  0, 1, 0, 1, -1, 0};
void IRAM_ATTR ISR_Exp_Enc_L() {
  portENTER_CRITICAL_ISR(&s_qem_mux);
  uint32_t in = REG_READ(GPIO_IN_REG);
  uint8_t c = (((in >> PIN_ENC_L_A) & 1U) << 1) | ((in >> PIN_ENC_L_B) & 1U);
  s_qem_cnt_L += QEM_LUT[(s_qem_state_L << 2) | c];
  s_qem_state_L = c;
  portEXIT_CRITICAL_ISR(&s_qem_mux);
}
void IRAM_ATTR ISR_Exp_Enc_R() {
  portENTER_CRITICAL_ISR(&s_qem_mux);
  uint32_t in = REG_READ(GPIO_IN_REG);
  uint8_t c = (((in >> PIN_ENC_R_A) & 1U) << 1) | ((in >> PIN_ENC_R_B) & 1U);
  s_qem_cnt_R += QEM_LUT[(s_qem_state_R << 2) | c];
  s_qem_state_R = c;
  portEXIT_CRITICAL_ISR(&s_qem_mux);
}
#endif

class MotorEncoder {
public:
  MotorEncoder()
      : m_v_meas_L(0), m_v_meas_R(0), m_last_ds_L(0), m_last_ds_R(0),
        m_total_dist_mm(0), m_curr_pwmL(0), m_curr_pwmR(0) {}
  void init() {
    pinMode(PIN_AIN1, OUTPUT);
    pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_BIN1, OUTPUT);
    pinMode(PIN_BIN2, OUTPUT);
    pinMode(PIN_PWMA, OUTPUT);
    pinMode(PIN_PWMB, OUTPUT);
    if (PIN_STBY >= 0) {
      pinMode((uint8_t)PIN_STBY, OUTPUT);
      digitalWrite((uint8_t)PIN_STBY, HIGH);
    }
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
#if defined(ESP_ARDUINO_VERSION) &&                                            \
    (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcAttach(PIN_PWMA, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttach(PIN_PWMB, PWM_FREQ_HZ, PWM_RES_BITS);
#else
    ledcSetup(LEDC_CH_LEFT, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcSetup(LEDC_CH_RIGHT, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(PIN_PWMA, LEDC_CH_LEFT);
    ledcAttachPin(PIN_PWMB, LEDC_CH_RIGHT);
#endif
#if USE_REAL_ROBOT_PINOUT
    pinMode(PIN_ENC_L_A, INPUT_PULLUP);
    pinMode(PIN_ENC_L_B, INPUT_PULLUP);
    pinMode(PIN_ENC_R_A, INPUT_PULLUP);
    pinMode(PIN_ENC_R_B, INPUT_PULLUP);
    s_qem_state_L =
        (uint8_t)((digitalRead(PIN_ENC_L_A) << 1) | digitalRead(PIN_ENC_L_B));
    s_qem_state_R =
        (uint8_t)((digitalRead(PIN_ENC_R_A) << 1) | digitalRead(PIN_ENC_R_B));
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), ISR_Exp_Enc_L, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), ISR_Exp_Enc_L, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), ISR_Exp_Enc_R, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), ISR_Exp_Enc_R, CHANGE);
#else
    initPCNTUnit(0, PIN_ENC_L_A, PIN_ENC_L_B);
    initPCNTUnit(1, PIN_ENC_R_A, PIN_ENC_R_B);
#endif
    resetOdometry();
    coast();
  }
  void resetOdometry() {
#if USE_REAL_ROBOT_PINOUT
    portENTER_CRITICAL(&s_qem_mux);
    s_qem_cnt_L = 0;
    s_qem_cnt_R = 0;
    portEXIT_CRITICAL(&s_qem_mux);
#else
    pcnt_counter_clear(PCNT_UNIT_0);
    pcnt_counter_clear(PCNT_UNIT_1);
#endif
    m_v_meas_L = 0;
    m_v_meas_R = 0;
    m_last_ds_L = 0;
    m_last_ds_R = 0;
    m_total_dist_mm = 0;
    m_curr_pwmL = 0;
    m_curr_pwmR = 0;
    for (uint8_t i = 0; i < VEL_WIN_N; ++i) {
      m_dsL_win[i] = 0.0f;
      m_dsR_win[i] = 0.0f;
      m_dt_win[i] = CONTROL_DT_SEC;
    }
    m_win_idx = 0;
  }
  void readOdometry(float dt, float &out_vL, float &out_vR, float &out_ds) {
    if (!(dt > 0.0f))
      dt = CONTROL_DT_SEC;
    int16_t pulses_L = 0, pulses_R = 0;
#if USE_REAL_ROBOT_PINOUT
    portENTER_CRITICAL(&s_qem_mux);
    pulses_L = (int16_t)(s_qem_cnt_L * ENC_L_SIGN);
    pulses_R = (int16_t)(s_qem_cnt_R * ENC_R_SIGN);
    s_qem_cnt_L = 0;
    s_qem_cnt_R = 0;
    portEXIT_CRITICAL(&s_qem_mux);
#else
    pcnt_get_counter_value(PCNT_UNIT_0, &pulses_L);
    pcnt_counter_clear(PCNT_UNIT_0);
    pcnt_get_counter_value(PCNT_UNIT_1, &pulses_R);
    pcnt_counter_clear(PCNT_UNIT_1);
    pulses_L *= ENC_L_SIGN;
    pulses_R *= ENC_R_SIGN;
#endif
    float ds_L = (float)pulses_L * MM_PER_PULSE_4X;
    float ds_R = (float)pulses_R * MM_PER_PULSE_4X;
    m_last_ds_L = ds_L;
    m_last_ds_R = ds_R;
    // Cua so truot 5ms (5 mau) chong nhay bac thang luong tu encoder 408 PPR o 1000Hz
    m_dsL_win[m_win_idx] = ds_L;
    m_dsR_win[m_win_idx] = ds_R;
    m_dt_win[m_win_idx] = dt;
    m_win_idx = (m_win_idx + 1U) % VEL_WIN_N;
    float sum_dsL = 0.0f, sum_dsR = 0.0f, sum_dt = 0.0f;
    for (uint8_t i = 0; i < VEL_WIN_N; ++i) {
      sum_dsL += m_dsL_win[i];
      sum_dsR += m_dsR_win[i];
      sum_dt += m_dt_win[i];
    }
    float v_inst_L = (sum_dt > 0.0f) ? ((sum_dsL * 0.001f) / sum_dt) : 0.0f;
    float v_inst_R = (sum_dt > 0.0f) ? ((sum_dsR * 0.001f) / sum_dt) : 0.0f;
    m_v_meas_L = 0.80f * m_v_meas_L + 0.20f * v_inst_L;
    m_v_meas_R = 0.80f * m_v_meas_R + 0.20f * v_inst_R;
    out_vL = m_v_meas_L;
    out_vR = m_v_meas_R;
    out_ds = (ds_L + ds_R) * 0.5f;
    m_total_dist_mm += out_ds;
  }
  float getLastDsL() const { return m_last_ds_L; }
  float getLastDsR() const { return m_last_ds_R; }
  void setOutput(int16_t target_pwmL, int16_t target_pwmR, float dt,
                 float slew_rate = PWM_SLEW_RATE_MAX) {
    if (!(dt > 0.0f))
      dt = CONTROL_DT_SEC;
    float max_chg = slew_rate * dt;
    m_curr_pwmL +=
        constrain((float)target_pwmL - m_curr_pwmL, -max_chg, max_chg);
    m_curr_pwmR +=
        constrain((float)target_pwmR - m_curr_pwmR, -max_chg, max_chg);
    setMotorRaw(
        PIN_AIN1, PIN_AIN2, LEDC_CH_LEFT,
        (int16_t)constrain((int32_t)m_curr_pwmL, -PWM_MAX_DUTY, PWM_MAX_DUTY));
    setMotorRaw(
        PIN_BIN1, PIN_BIN2, LEDC_CH_RIGHT,
        (int16_t)constrain((int32_t)m_curr_pwmR, -PWM_MAX_DUTY, PWM_MAX_DUTY));
  }
  void activeBrake() {
    m_curr_pwmL = 0;
    m_curr_pwmR = 0;
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, HIGH);
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, HIGH);
#if defined(ESP_ARDUINO_VERSION) &&                                            \
    (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcWrite(PIN_PWMA, PWM_MAX_DUTY);
    ledcWrite(PIN_PWMB, PWM_MAX_DUTY);
#else
    ledcWrite(LEDC_CH_LEFT, PWM_MAX_DUTY);
    ledcWrite(LEDC_CH_RIGHT, PWM_MAX_DUTY);
#endif
  }
  void coast() {
    m_curr_pwmL = 0;
    m_curr_pwmR = 0;
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
#if defined(ESP_ARDUINO_VERSION) &&                                            \
    (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcWrite(PIN_PWMA, 0);
    ledcWrite(PIN_PWMB, 0);
#else
    ledcWrite(LEDC_CH_LEFT, 0);
    ledcWrite(LEDC_CH_RIGHT, 0);
#endif
  }
  float getTotalDistance() const { return m_total_dist_mm; }
  float getCurrPwmL() const { return m_curr_pwmL; }
  float getCurrPwmR() const { return m_curr_pwmR; }

private:
#if !USE_REAL_ROBOT_PINOUT
  void initPCNTUnit(uint8_t unit_id, int pinA, int pinB) {
    pcnt_unit_t unit = (pcnt_unit_t)unit_id;
    pcnt_config_t cfg0 = {};
    cfg0.pulse_gpio_num = pinA;
    cfg0.ctrl_gpio_num = pinB;
    cfg0.channel = PCNT_CHANNEL_0;
    cfg0.unit = unit;
    cfg0.pos_mode = PCNT_COUNT_DEC;
    cfg0.neg_mode = PCNT_COUNT_INC;
    cfg0.lctrl_mode = PCNT_MODE_KEEP;
    cfg0.hctrl_mode = PCNT_MODE_REVERSE;
    cfg0.counter_h_lim = 30000;
    cfg0.counter_l_lim = -30000;
    pcnt_unit_config(&cfg0);

    pcnt_config_t cfg1 = {};
    cfg1.pulse_gpio_num = pinB;
    cfg1.ctrl_gpio_num = pinA;
    cfg1.channel = PCNT_CHANNEL_1;
    cfg1.unit = unit;
    cfg1.pos_mode = PCNT_COUNT_INC;
    cfg1.neg_mode = PCNT_COUNT_DEC;
    cfg1.lctrl_mode = PCNT_MODE_KEEP;
    cfg1.hctrl_mode = PCNT_MODE_REVERSE;
    cfg1.counter_h_lim = 30000;
    cfg1.counter_l_lim = -30000;
    pcnt_unit_config(&cfg1);

    pcnt_set_filter_value(unit, 100);
    pcnt_filter_enable(unit);
    pcnt_counter_pause(unit);
    pcnt_counter_clear(unit);
    pcnt_counter_resume(unit);
  }
#endif
  void setMotorRaw(uint8_t in1, uint8_t in2, uint8_t ledc_ch, int16_t pwm_val) {
    uint8_t pwm_pin = (ledc_ch == LEDC_CH_LEFT) ? PIN_PWMA : PIN_PWMB;
    (void)pwm_pin;
    (void)ledc_ch;
    uint32_t duty = (uint32_t)abs(pwm_val);
    if (duty > (uint32_t)PWM_MAX_DUTY)
      duty = (uint32_t)PWM_MAX_DUTY;
    if (pwm_val > 0) {
      digitalWrite(in1, HIGH);
      digitalWrite(in2, LOW);
    } else if (pwm_val < 0) {
      digitalWrite(in1, LOW);
      digitalWrite(in2, HIGH);
    } else {
      digitalWrite(in1, LOW);
      digitalWrite(in2, LOW);
      duty = 0;
    }
#if defined(ESP_ARDUINO_VERSION) &&                                            \
    (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
    ledcWrite(pwm_pin, duty);
#else
    ledcWrite(ledc_ch, duty);
#endif
  }
  static constexpr uint8_t VEL_WIN_N = 8;
  float m_dsL_win[VEL_WIN_N] = {0}, m_dsR_win[VEL_WIN_N] = {0},
        m_dt_win[VEL_WIN_N] = {0.001f, 0.001f, 0.001f, 0.001f,
                               0.001f, 0.001f, 0.001f, 0.001f};
  uint8_t m_win_idx = 0;
  float m_v_meas_L, m_v_meas_R, m_last_ds_L, m_last_ds_R, m_total_dist_mm,
      m_curr_pwmL, m_curr_pwmR;
};

class CascadeController {
public:
  CascadeController()
      : m_kp_base(DEFAULT_KP_BASE), m_kp_nonlin(DEFAULT_KP_NONLIN),
        m_kd_line(DEFAULT_KD_LINE), m_alpha_d(DEFAULT_ALPHA_EMA_D),
        m_v_max(DEFAULT_V_MAX), m_v_min(DEFAULT_V_MIN),
        m_k_curve_spd(DEFAULT_K_CURVE_SPD), m_k_rate_spd(DEFAULT_K_RATE_SPD),
        m_a_lat_max(2.6f), m_brake_win_mm(240.0f),
        m_straight_release_mm(160.0f), m_pwm_slew_max(9500.0f),
        m_corner_cap(0.48f), m_gap_speed(0.72f), m_maze_cap(0.54f),
        m_edge_cap(0.44f), m_inv_cap(0.75f), m_shortcut_cap(0.48f),
        m_sharp_pivot_diff(0.56f), m_prev_line_pos(0), m_filtered_deriv(0),
        m_kappa_filt(0), m_abs_kappa_filt(0), m_bend_sev(0),
        m_kwin_ds_diff_mm(0), m_kwin_ds_sum_mm(0), m_first_run(true),
        m_maxspeed_mode(false) {}

  void init() {
    m_pid_vel_L.init(DEFAULT_KP_MOTOR, DEFAULT_KI_MOTOR, 0, 1.0f, -PWM_MAX_DUTY,
                     PWM_MAX_DUTY, MOTOR_INTEGRAL_LIMIT);
    m_pid_vel_R.init(DEFAULT_KP_MOTOR, DEFAULT_KI_MOTOR, 0, 1.0f, -PWM_MAX_DUTY,
                     PWM_MAX_DUTY, MOTOR_INTEGRAL_LIMIT);
    reset();
  }
  void reset() {
    m_prev_line_pos = 0;
    m_filtered_deriv = 0;
    m_kappa_filt = 0;
    m_abs_kappa_filt = 0;
    m_bend_sev = 0;
    m_kwin_ds_diff_mm = 0;
    m_kwin_ds_sum_mm = 0;
    m_launch_t = 0.0f;
    m_first_run = true;
    m_pid_vel_L.reset();
    m_pid_vel_R.reset();
  }
  void setMaxspeedMode(bool enabled) { m_maxspeed_mode = enabled; }
  void resyncLinePosition(float pos) {
    m_prev_line_pos = pos;
    m_filtered_deriv = 0;
    m_first_run = false;
  }
  void dampIntegrals(float scale) {
    m_pid_vel_L.setIntegral(m_pid_vel_L.getIntegral() * scale);
    m_pid_vel_R.setIntegral(m_pid_vel_R.getIntegral() * scale);
  }
  void setOuterGains(float kp_base, float kp_nonlin, float kd_line,
                     float alpha_d) {
    m_kp_base = kp_base;
    m_kp_nonlin = kp_nonlin;
    m_kd_line = kd_line;
    m_alpha_d = alpha_d;
  }
  void setInnerGains(float kp_motor, float ki_motor) {
    m_pid_vel_L.setGains(kp_motor, ki_motor, 0);
    m_pid_vel_R.setGains(kp_motor, ki_motor, 0);
  }
  void setSpeedLimits(float v_min, float v_max) {
    m_v_min = v_min;
    m_v_max = v_max;
  }
  void setKCurveSpd(float k_curve) { m_k_curve_spd = k_curve; }
  void applyDynamicProfile(const SpeedProfile &prof) {
    m_a_lat_max = prof.a_lat_max;
    m_brake_win_mm = prof.brake_win_mm;
    m_straight_release_mm = prof.straight_release_mm;
    m_pwm_slew_max = prof.pwm_slew_max;
    m_corner_cap = prof.corner_cap;
    m_gap_speed = prof.gap_speed;
    m_maze_cap = prof.maze_cap;
    m_edge_cap = prof.edge_cap;
    m_inv_cap = prof.inv_cap;
    m_shortcut_cap = prof.shortcut_cap;
    m_sharp_pivot_diff = prof.sharp_pivot_diff;
  }
  float getPwmSlewMax() const { return m_pwm_slew_max; }
  float getKpBase() const { return m_kp_base; }
  float getKpNonlin() const { return m_kp_nonlin; }
  float getKdLine() const { return m_kd_line; }
  float getVMin() const { return m_v_min; }
  float getVMax() const { return m_v_max; }
  float getKCurveSpd() const { return m_k_curve_spd; }
  float getKpMotor() const { return m_pid_vel_L.getKp(); }
  float getKiMotor() const { return m_pid_vel_L.getKi(); }
  float getKappaFilt() const { return m_kappa_filt; }

  void update(const ControlInput &in, ControlOutput &out) {
    out.release_corner_brake = false;
    float dt = (in.dt > 0.0f) ? in.dt : CONTROL_DT_SEC;
    if (in.fsm_state == RobotState::RUNNING && in.ds_step_mm > 0.0f &&
        (in.v_meas_L + in.v_meas_R) > 0.20f) {
      if (in.ds_step_mm > 0.25f) {
        float k_inst =
            constrain(((in.ds_L - in.ds_R) / WHEEL_TRACK_MM) /
                          (in.ds_step_mm * 0.001f),
                      -15.0f, 15.0f);
        m_kappa_filt = 0.92f * m_kappa_filt + 0.08f * k_inst;
      }
      // Integrate differential wheel travel over a 12 mm spatial window so 1-ms
      // encoder quantization pulses do not masquerade as curvature on straights.
      m_kwin_ds_diff_mm += (in.ds_L - in.ds_R);
      m_kwin_ds_sum_mm += in.ds_step_mm;
      if (m_kwin_ds_sum_mm >= 12.0f) {
        float k_win = constrain(
            (m_kwin_ds_diff_mm / WHEEL_TRACK_MM) / (m_kwin_ds_sum_mm * 0.001f),
            -15.0f, 15.0f);
        float k_abs = fabsf(k_win);
        m_abs_kappa_filt =
            (k_abs >= m_abs_kappa_filt)
                ? (m_abs_kappa_filt + 0.55f * (k_abs - m_abs_kappa_filt))
                : (m_abs_kappa_filt + 0.14f * (k_abs - m_abs_kappa_filt));
        m_kwin_ds_diff_mm = 0.0f;
        m_kwin_ds_sum_mm = 0.0f;
      }
    } else if (in.fsm_state == RobotState::LINE_LOST) {
      m_kwin_ds_diff_mm = 0.0f;
      m_kwin_ds_sum_mm = 0.0f;
      m_kappa_filt *= 0.96f;
      m_abs_kappa_filt *= 0.98f;
    }

    float e_norm = in.line_error * 0.001f;
    float kp_eff = m_kp_base + m_kp_nonlin * (e_norm * e_norm);
    float abs_err = fabsf(in.line_error);
    if (abs_err > 2000.0f) {
      kp_eff *= 1.0f + 0.45f * constrain((abs_err - 2000.0f) / 2220.0f,
                                         0.0f, 1.0f);
    }
    if (in.ctx.map_kp_scale > 0.1f) {
      kp_eff *= in.ctx.map_kp_scale;
    }
    if (m_first_run) {
      m_prev_line_pos = in.line_pos;
      m_filtered_deriv = 0;
      m_first_run = false;
    }
    float pos_rate = (in.line_pos - m_prev_line_pos) / dt;
    m_prev_line_pos = in.line_pos;
    float d_raw = constrain(m_kd_line * pos_rate, -0.75f, 0.75f);
    m_filtered_deriv = m_alpha_d * d_raw + (1.0f - m_alpha_d) * m_filtered_deriv;
    // Deadbanded, smoothed-attack / distance-based slow-release bend severity
    float err_sev = constrain((abs_err - 250.0f) / 2150.0f, 0.0f, 1.0f);
    float deriv_excess = fmaxf(0.0f, fabsf(m_filtered_deriv) - 0.45f);
    float sev_raw = constrain(err_sev + deriv_excess * 0.25f, 0.0f, 1.0f);
    float sev_rel = constrain(in.ds_step_mm / 90.0f, 0.002f, 0.15f);
    float sev_alpha = (sev_raw >= m_bend_sev) ? 0.08f : sev_rel;
    m_bend_sev += sev_alpha * (sev_raw - m_bend_sev);
    if (in.ctx.overshoot_damped && abs_err < 1400.0f && m_bend_sev < 0.45f)
      kp_eff *= 0.78f;
    float delta_v_cmd =
        constrain(kp_eff * in.line_error + m_filtered_deriv, -1.15f, 1.15f);
    float v_base;
    if (in.fsm_state == RobotState::LINE_LOST) {
      v_base = in.ctx.lost_was_sharp_corner ? -0.04f : V_PIVOT_BASE;
      float v_piv =
          in.ctx.lost_was_sharp_corner ? m_sharp_pivot_diff : V_PIVOT_DIFF;
      delta_v_cmd = ((in.line_pos >= 0.0f) ? 1.0f : -1.0f) * v_piv;
    } else if (in.fsm_state == RobotState::CROSSING_BLANK ||
               in.fsm_state == RobotState::GAP_BRIDGE) {
      m_kwin_ds_diff_mm = 0.0f;
      m_kwin_ds_sum_mm = 0.0f;
      m_filtered_deriv = 0.0f;
      delta_v_cmd =
          (in.fsm_state == RobotState::GAP_BRIDGE && !in.ctx.force_straight_gap)
              ? constrain(0.00018f * (0.5f * in.ctx.avg_curve_err +
                                      0.5f * in.ctx.last_valid_err),
                          -0.18f, 0.18f)
              : 0.0f;
      float avg_int =
          0.5f * (m_pid_vel_L.getIntegral() + m_pid_vel_R.getIntegral());
      m_pid_vel_L.setIntegral(avg_int);
      m_pid_vel_R.setIntegral(avg_int);
      // Khi vao trong o Finish (da chay > 12m & mat line thang), ham toc ngay ve m_v_min de phanh gon trong o 300x300mm!
      v_base = (in.fsm_state == RobotState::GAP_BRIDGE)
                   ? (in.ctx.in_finish_approach
                          ? m_v_min
                          : constrain(m_gap_speed, m_v_min, m_v_max))
                   : constrain(fminf(m_v_max * 0.85f, 0.78f), m_v_min, m_v_max);
    } else {
      float v_max_eff = m_v_max;
      if (in.ctx.map_sprint_boost > 0.0f && abs_err < 750.0f &&
          in.ctx.corner_dir == 0 && m_bend_sev < 0.28f) {
        v_max_eff = fminf(1.38f, m_v_max + in.ctx.map_sprint_boost);
      }
      bool fast_mode = (v_max_eff > 0.90f);
      v_base = constrain(v_max_eff - m_k_curve_spd * abs_err -
                             m_k_rate_spd * fabsf(m_filtered_deriv),
                         m_v_min, v_max_eff);
      if (m_bend_sev > 0.22f) {
        float bend_drop = fast_mode ? 0.92f : 0.78f;
        float v_bend =
            v_max_eff - (m_bend_sev - 0.22f) * (v_max_eff - m_v_min) * bend_drop;
        if (v_bend < v_base)
          v_base = (v_bend > m_v_min) ? v_bend : m_v_min;
      }
      float k_eff = fmaxf(fabsf(m_kappa_filt), m_abs_kappa_filt);
      if (k_eff > 1.2f) {
        float v_curve_cap = sqrtf(m_a_lat_max / k_eff);
        float eff_cap = (m_v_min > v_curve_cap) ? m_v_min : v_curve_cap;
        if (eff_cap < v_base)
          v_base = eff_cap;
      }
      float release_dist = (in.ctx.map_sprint_boost > 0.0f)
                               ? fminf(90.0f, m_straight_release_mm)
                               : m_straight_release_mm;
      bool max_straight_sprint =
          (m_maxspeed_mode || in.ctx.map_sprint_boost > 0.0f) &&
          !in.ctx.in_maze && !in.inverted_mode &&
          in.ctx.pre_lost_straight_dist_mm > release_dist &&
          abs_err < 450.0f && k_eff < 0.80f &&
          m_bend_sev < 0.24f && in.ctx.corner_dir == 0;
      float corner_brake_dist = in.ctx.corner_brake_dist_mm;
      if (in.ctx.pre_lost_straight_dist_mm > release_dist &&
          abs_err < 650.0f && k_eff < 0.9f &&
          in.ctx.corner_dir == 0) {
        corner_brake_dist = 999.0f;
        out.release_corner_brake = true;
      }
      if (max_straight_sprint) {
        v_base = v_max_eff;
      }
      if (in.ctx.in_maze) {
        float maze_lim = (m_v_min > m_maze_cap) ? m_v_min : m_maze_cap;
        if (maze_lim < v_base)
          v_base = maze_lim;
      }
      float edge_lim = in.ctx.in_maze ? V_CORNER_MAX : m_edge_cap;
      float edge_err_th = fast_mode ? 2000.0f : 2600.0f;
      if (abs_err > edge_err_th && edge_lim < v_base)
        v_base = edge_lim;
      if (in.ctx.in_bump_zone || in.ctx.recent_bump_dist_mm < 550.0f) {
        // Giam toc som truoc va trong cum go giam toc cuoi san (~0.45 m/s) de KHONG nay xe & phanh gon vao Finish
        float bump_lim = 0.45f;
        float bump_cap = (m_v_min > bump_lim) ? m_v_min : bump_lim;
        if (bump_cap < v_base)
          v_base = bump_cap;
      }
      if ((in.inverted_mode && k_eff < 1.6f) ||
          (in.ctx.inv_straight_exit && in.ctx.recent_inv_exit_dist_mm < 140.0f)) {
        float inv_cap = (m_v_min > m_inv_cap) ? m_v_min : m_inv_cap;
        if (inv_cap < v_base)
          v_base = inv_cap;
      }
      float brake_window_mm = (in.ctx.recent_gap_dist_mm < 900.0f)
                                  ? fminf(140.0f, m_brake_win_mm)
                                  : m_brake_win_mm;
      if (in.ctx.corner_dir != 0 || corner_brake_dist < brake_window_mm) {
        float cc = in.ctx.in_maze ? fminf(m_corner_cap, 0.50f) : m_corner_cap; // to ong giu 0.50
        float eff_corner_cap = (m_v_min > cc) ? m_v_min : cc;
        if (eff_corner_cap < v_base)
          v_base = eff_corner_cap;
      }
      if (in.ctx.passed_gap_after_inv &&
          in.ctx.shortcut_punch_dist_mm < 200.0f &&
          abs_err > 600.0f && m_shortcut_cap < v_base) {
        v_base = m_shortcut_cap;
      }
      if (in.ctx.map_v_cap > 0.05f) {
        float mcap = (in.ctx.map_v_cap <= 0.53f && in.ctx.passed_gap_after_inv)
                         ? in.ctx.map_v_cap // [V6.2] cho vat can: khong bi v_min keo len
                         : ((m_v_min > in.ctx.map_v_cap) ? m_v_min : in.ctx.map_v_cap);
        if (mcap < v_base)
          v_base = mcap;
      }
      if (in.ctx.top_bar_cap < v_base)
        v_base = fmaxf(in.ctx.top_bar_cap, 0.40f);
      if (in.obstacle_slow_active) {
        float obs_cap = OBSTACLE_APPROACH_VEL_MPS;
        if (obs_cap < v_base)
          v_base = obs_cap;
      }
      // Khoi dong mem (Soft-Start) chong boc dau luc xuat phat:
      // Mode 1 (CHAM): tang toc em tu 0.12 -> 0.85 m/s trong ~0.63s | Mode 2..4: ~1.8 m/s^2
      m_launch_t = fminf(m_launch_t + dt, 2.0f);
      float launch_accel = (m_v_max <= 0.90f) ? 1.15f : 1.80f;
      float v_launch_cap = 0.12f + launch_accel * m_launch_t;
      if (v_launch_cap < v_base)
        v_base = v_launch_cap;
      // Allow controlled inner-wheel braking on tight outer-edge corners / gear teeth
      float rev_max = fast_mode ? 0.38f : 0.22f;
      float rev_allow =
          (abs_err > 1600.0f)
              ? (rev_max * constrain((abs_err - 1600.0f) / 1400.0f, 0.0f, 1.0f))
              : 0.0f;
      float max_diff_track = v_base + rev_allow;
      delta_v_cmd = constrain(delta_v_cmd, -max_diff_track, max_diff_track);
    }
    out.v_base_cmd = v_base;
    float v_L_target = v_base + delta_v_cmd;
    float v_R_target = v_base - delta_v_cmd;
    // Differential steering desaturation: shed excess from outer wheel onto inner wheel braking
    if (in.fsm_state != RobotState::LINE_LOST) {
      if (v_L_target > V_WHEEL_SAT_MPS) {
        v_R_target = constrain(v_R_target - (v_L_target - V_WHEEL_SAT_MPS),
                               -V_WHEEL_SAT_MPS, V_WHEEL_SAT_MPS);
        v_L_target = V_WHEEL_SAT_MPS;
      } else if (v_R_target > V_WHEEL_SAT_MPS) {
        v_L_target = constrain(v_L_target - (v_R_target - V_WHEEL_SAT_MPS),
                               -V_WHEEL_SAT_MPS, V_WHEEL_SAT_MPS);
        v_R_target = V_WHEEL_SAT_MPS;
      }
      v_L_target = constrain(v_L_target, -V_WHEEL_SAT_MPS, V_WHEEL_SAT_MPS);
      v_R_target = constrain(v_R_target, -V_WHEEL_SAT_MPS, V_WHEEL_SAT_MPS);
    }
    out.v_L_cmd = v_L_target;
    out.v_R_cmd = v_R_target;

    auto calc_ff = [](float v_ref) -> float {
      float a = fabsf(v_ref);
      if (a > 0.005f) {
        float dz = (a < 0.06f) ? (MOTOR_DEADZONE_PWM * (a / 0.06f))
                               : MOTOR_DEADZONE_PWM;
        return ((v_ref > 0.0f) ? 1.0f : -1.0f) * dz + MOTOR_KV_FF * v_ref;
      }
      return 0.0f;
    };
    out.eff_slew_rate =
        (in.fsm_state == RobotState::LINE_LOST)
            ? (in.ctx.lost_was_sharp_corner ? 28000.0f : 24000.0f)
            : ((in.ctx.recent_lost_dist_mm < 60.0f || in.ctx.in_maze)
                   ? 24000.0f
                   : m_pwm_slew_max);
    if (m_launch_t < 0.45f && in.fsm_state == RobotState::RUNNING) {
      out.eff_slew_rate = fminf(out.eff_slew_rate, 2200.0f);
    }
    float bat_comp = (in.bat_voltage >= V_BAT_MIN_SAFE)
                         ? (V_BAT_NOMINAL / in.bat_voltage)
                         : 1.0f;
    // Cap PID anti-windup at active slew so soft-start / LINE_LOST does not wind up I
    float max_delta = fminf(m_pwm_slew_max, out.eff_slew_rate) * dt;
    float u_L = m_pid_vel_L.compute(v_L_target, in.v_meas_L, dt,
                                    calc_ff(v_L_target), in.curr_pwm_L - max_delta,
                                    in.curr_pwm_L + max_delta, bat_comp);
    float u_R = m_pid_vel_R.compute(v_R_target, in.v_meas_R, dt,
                                    calc_ff(v_R_target), in.curr_pwm_R - max_delta,
                                    in.curr_pwm_R + max_delta, bat_comp);
    out.pwm_L = (int16_t)constrain((int32_t)(u_L * bat_comp), -PWM_MAX_DUTY,
                                   PWM_MAX_DUTY);
    out.pwm_R = (int16_t)constrain((int32_t)(u_R * bat_comp), -PWM_MAX_DUTY,
                                   PWM_MAX_DUTY);
  }

  void updateVelocityDirect(float v_L_target, float v_R_target,
                            float v_meas_L, float v_meas_R, float curr_pwm_L,
                            float curr_pwm_R, float bat_voltage, float dt,
                            float slew_rate, int16_t &out_pwm_L,
                            int16_t &out_pwm_R) {
    if (!(dt > 0.0f))
      dt = CONTROL_DT_SEC;
    v_L_target = constrain(v_L_target, -V_WHEEL_SAT_MPS, V_WHEEL_SAT_MPS);
    v_R_target = constrain(v_R_target, -V_WHEEL_SAT_MPS, V_WHEEL_SAT_MPS);
    auto calc_ff = [](float v_ref) -> float {
      float a = fabsf(v_ref);
      if (a > 0.005f) {
        float dz = (a < 0.06f) ? (MOTOR_DEADZONE_PWM * (a / 0.06f))
                               : MOTOR_DEADZONE_PWM;
        return ((v_ref > 0.0f) ? 1.0f : -1.0f) * dz + MOTOR_KV_FF * v_ref;
      }
      return 0.0f;
    };
    float bat_comp = (bat_voltage >= V_BAT_MIN_SAFE)
                         ? (V_BAT_NOMINAL / bat_voltage)
                         : 1.0f;
    float max_delta = slew_rate * dt;
    float u_L = m_pid_vel_L.compute(v_L_target, v_meas_L, dt,
                                    calc_ff(v_L_target), curr_pwm_L - max_delta,
                                    curr_pwm_L + max_delta, bat_comp);
    float u_R = m_pid_vel_R.compute(v_R_target, v_meas_R, dt,
                                    calc_ff(v_R_target), curr_pwm_R - max_delta,
                                    curr_pwm_R + max_delta, bat_comp);
    out_pwm_L = (int16_t)constrain((int32_t)(u_L * bat_comp), -PWM_MAX_DUTY,
                                   PWM_MAX_DUTY);
    out_pwm_R = (int16_t)constrain((int32_t)(u_R * bat_comp), -PWM_MAX_DUTY,
                                   PWM_MAX_DUTY);
  }

private:
  float m_kp_base, m_kp_nonlin, m_kd_line, m_alpha_d, m_v_max, m_v_min,
      m_k_curve_spd, m_k_rate_spd;
  float m_a_lat_max, m_brake_win_mm, m_straight_release_mm, m_pwm_slew_max,
      m_corner_cap, m_gap_speed, m_maze_cap, m_edge_cap, m_inv_cap,
      m_shortcut_cap, m_sharp_pivot_diff;
  float m_prev_line_pos, m_filtered_deriv, m_kappa_filt, m_abs_kappa_filt,
      m_bend_sev, m_kwin_ds_diff_mm, m_kwin_ds_sum_mm, m_launch_t = 0.0f;
  bool m_first_run, m_maxspeed_mode;
  DiscretePID m_pid_vel_L, m_pid_vel_R;
};

static Preferences s_prefs;
class StorageNVS {
public:
  void init() { s_prefs.begin("line_bot_q19", false); }
  static uint32_t calculateChecksum(const NVS_ConfigPacket &pkt) {
    const uint8_t *p = reinterpret_cast<const uint8_t *>(&pkt);
    size_t len = offsetof(NVS_ConfigPacket, crc);
    uint32_t sum1 = 0xffff, sum2 = 0xffff;
    while (len) {
      size_t tlen = len > 359 ? 359 : len;
      len -= tlen;
      do {
        sum1 += *p++;
        sum2 += sum1;
      } while (--tlen);
      sum1 = (sum1 & 0xffff) + (sum1 >> 16);
      sum2 = (sum2 & 0xffff) + (sum2 >> 16);
    }
    sum1 = (sum1 & 0xffff) + (sum1 >> 16);
    sum2 = (sum2 & 0xffff) + (sum2 >> 16);
    return (sum2 << 16) | sum1;
  }
  void getDefaults(NVS_ConfigPacket &pkt) {
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic = NVS_MAGIC_SIGNATURE;
    for (int i = 0; i < 8; ++i) {
      pkt.adc_min[i] = 350;
      pkt.adc_max[i] = 3600;
    }
    pkt.kp_base = DEFAULT_KP_BASE;
    pkt.kp_nonlin = DEFAULT_KP_NONLIN;
    pkt.kd_line = DEFAULT_KD_LINE;
    pkt.kp_motor = DEFAULT_KP_MOTOR;
    pkt.ki_motor = DEFAULT_KI_MOTOR;
    pkt.v_max = DEFAULT_V_MAX;
    pkt.v_min = DEFAULT_V_MIN;
    pkt.k_curve_spd = DEFAULT_K_CURVE_SPD;
    pkt.speed_mode = static_cast<uint8_t>(DEFAULT_SPEED_MODE);
    pkt.crc = calculateChecksum(pkt);
  }
  bool load(NVS_ConfigPacket &pkt) {
    if (!s_prefs.isKey("config_pkt")) {
      getDefaults(pkt);
      return false;
    }
    NVS_ConfigPacket loaded;
    if (s_prefs.getBytes("config_pkt", &loaded, sizeof(loaded)) !=
            sizeof(loaded) ||
        loaded.magic != NVS_MAGIC_SIGNATURE ||
        loaded.crc != calculateChecksum(loaded)) {
      getDefaults(pkt);
      return false;
    }
    pkt = loaded;
    return true;
  }
  bool save(const NVS_ConfigPacket &pkt) {
    NVS_ConfigPacket to_save = pkt;
    to_save.magic = NVS_MAGIC_SIGNATURE;
    to_save.crc = calculateChecksum(to_save);
    return s_prefs.putBytes("config_pkt", &to_save, sizeof(to_save)) ==
           sizeof(to_save);
  }
};

static portMUX_TYPE s_telem_mux = portMUX_INITIALIZER_UNLOCKED;
static RobotTelemetry s_telem_snapshot = {};

struct TofSnapshot {
  bool ready;
  bool in_range;
  uint16_t raw_mm;
  int16_t dist_mm;
  int16_t trig_mm; // [V6.1] nguong ne hien hanh (bam theo nen san)
  uint8_t hit_streak;
  uint32_t last_update_ms;
};

static portMUX_TYPE s_tof_mux = portMUX_INITIALIZER_UNLOCKED;

class TofSensor {
public:
  TofSensor()
      : m_ok(false), m_snap{false, false, 0, 9999, 85, 0, 0} {}

  void scanI2C() {
    Serial.printf("[TOF] Dang quet I2C (SDA=%u, SCL=%u)...\n",
                  (unsigned)PIN_TOF_SDA, (unsigned)PIN_TOF_SCL);
    int found = 0;
    for (uint8_t addr = 1; addr < 127; addr++) {
      Wire.beginTransmission(addr);
      if (Wire.endTransmission() == 0) {
        Serial.printf("  -> Thay thiet bi tai 0x%02X%s\n", addr,
                      (addr == 0x29) ? " (VL53L0X)" : "");
        found++;
      }
    }
    if (found == 0) {
      Serial.println(
          "  -> KHONG thay thiet bi I2C nao! Kiem tra day VCC/GND/SDA/SCL.");
    }
  }

  bool init() {
    Wire.begin(PIN_TOF_SDA, PIN_TOF_SCL);
    Wire.setClock(100000); // 100kHz on dinh nhat tren day thuc te
    Wire.setTimeOut(50);
    scanI2C();

    // Dung che do do lien tuc cu (neu ESP32 vua soft-reset ma VL53L0X chua mat nguon)
    Wire.beginTransmission(0x29);
    Wire.write(0x00);
    Wire.write(0x00);
    Wire.endTransmission();
    delay(30);

    m_ok = false;
    for (int attempt = 0; attempt < 3 && !m_ok; ++attempt) {
      if (attempt > 0)
        delay(60);
      m_ok = m_lox.begin(0x29, false, &Wire,
                         Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED);
    }
    portENTER_CRITICAL(&s_tof_mux);
    m_snap.ready = m_ok;
    m_snap.in_range = false;
    m_snap.raw_mm = 0;
    m_snap.dist_mm = 9999;
    m_snap.hit_streak = 0;
    m_snap.last_update_ms = millis();
    portEXIT_CRITICAL(&s_tof_mux);

    if (!m_ok) {
      Serial.println("[TOF] [LOI] Khong khoi dong duoc VL53L0X! Xe van chay do "
                     "line binh thuong (tat tranh vat can).");
      return false;
    }
    m_lox.startRangeContinuous(20);
    Serial.printf("[TOF] [OK] VL53L0X san sang! Offset=%dmm | Slow=%dmm | "
                  "Trigger=%dmm | Dir=%s\n",
                  TOF_OFFSET_MM, OBSTACLE_SLOW_DIST_MM, OBSTACLE_TRIGGER_MM,
                  (OBSTACLE_AVOID_DIR > 0) ? "PHAI" : "TRAI");
    return true;
  }

  // Chi goi tu Task Core 0 de KHONG lam tre vong 1000 Hz tren Core 1
  void poll() {
    if (!m_ok)
      return;
    if (!m_lox.isRangeComplete())
      return;
    uint16_t raw = m_lox.readRangeResult();
    uint32_t now = millis();
    bool valid = (raw >= TOF_VALID_MIN_MM && raw <= TOF_VALID_MAX_MM);
    int16_t dist =
        valid ? (int16_t)constrain((int)raw + TOF_OFFSET_MM, 0,
                                   (int)TOF_VALID_MAX_MM)
              : 9999;
    portENTER_CRITICAL(&s_tof_mux);
    m_snap.ready = true;
    m_snap.in_range = valid;
    m_snap.raw_mm = raw;
    m_snap.dist_mm = dist;
    m_snap.last_update_ms = now;
    // [V6.1] Nen san: mat ToF luon thay san (log that: 137..175 mm). Theo doi muc nay lien tuc
    // roi moi coi la vat can khi so do THAP HON HAN nen san.
    if (valid && dist > 90) {
      float d = fminf((float)dist, 320.0f);
      if (m_floor_mm <= 0.0f)
        m_floor_mm = d;
      float k = (d < m_floor_mm - 18.0f) ? 0.004f : ((d > m_floor_mm + 15.0f) ? 0.08f : 0.03f); // vat can khong keo nen san xuong
      m_floor_mm += k * (d - m_floor_mm);
    }
    float trig = fminf((float)OBSTACLE_TRIGGER_MM, m_floor_mm - TOF_FLOOR_MARGIN_MM);
    trig = fmaxf(trig, 85.0f);
    m_snap.trig_mm = (int16_t)trig;
    if (valid && dist <= m_snap.trig_mm) {
      if (m_snap.hit_streak < 255)
        m_snap.hit_streak++;
    } else {
      m_snap.hit_streak = 0;
    }
    portEXIT_CRITICAL(&s_tof_mux);
  }

  void getSnapshot(TofSnapshot &out) const {
    portENTER_CRITICAL(&s_tof_mux);
    out = m_snap;
    portEXIT_CRITICAL(&s_tof_mux);
  }

private:
  Adafruit_VL53L0X m_lox;
  float m_floor_mm = 0.0f;
  bool m_ok;
  TofSnapshot m_snap;
};


// [V6.1] Tu do vet banh hieu dung moi luot: goc giua 4 doan thang dau tien da biet chinh xac
// (xuat phat -> tam den 180 do, -> canh ngang -120 do, -> truoc to ong +180 do).
class YawCal {
public:
  void reset() {
    m_th = 0.0f;
    for (int i = 0; i < 4; ++i)
      m_a[i] = m_n[i] = 0.0f;
    m_done = false;
    YAW_TRACK_MM = YAW_TRACK_NOM_MM;
  }
  void track(float ds_L, float ds_R, float err, bool running, bool inv_ok, float inv_d,
             float total_d) {
    if (m_done)
      return;
    m_th += (ds_L - ds_R) / YAW_TRACK_NOM_MM;
    int k = -1;
    if (!inv_ok && total_d > 120.0f && total_d < 420.0f)
      k = 0;
    else if (inv_ok && inv_d > 40.0f && inv_d < 320.0f)
      k = 1;
    else if (inv_ok && inv_d > 680.0f && inv_d < 1050.0f)
      k = 2;
    else if (inv_ok && inv_d > 1880.0f && inv_d < 2040.0f)
      k = 3;
    if (k >= 0 && running && fabsf(err) < 450.0f) {
      m_a[k] += m_th;
      m_n[k] += 1.0f;
    }
    if (inv_ok && inv_d > 2060.0f && inv_d < 2600.0f)
      finish();
  }

private:
  void finish() {
    m_done = true;
    static const float REF[3] = {3.14159265f, -2.0943951f, 3.14159265f};
    float sum = 0.0f, ref = 0.0f;
    int n = 0;
    for (int i = 0; i < 3; ++i) {
      if (m_n[i] < 40.0f || m_n[i + 1] < 40.0f)
        continue;
      float q = (m_a[i + 1] / m_n[i + 1] - m_a[i] / m_n[i]) / REF[i];
      if (q < 0.85f || q > 1.22f) // cua do bi truot/xoay tim line -> bo
        continue;
      sum += q * fabsf(REF[i]);
      ref += fabsf(REF[i]);
      n++;
    }
    if (n >= 2)
      YAW_TRACK_MM = constrain(YAW_TRACK_NOM_MM * (1.0f + YAW_CAL_GAIN * (sum / ref - 1.0f)),
                               166.0f, 214.0f);
  }
  float m_th = 0.0f, m_a[4] = {0}, m_n[4] = {0};
  bool m_done = false;
};

// ==============================================================================
// [V6-2] Dinh vi trong vung HUST + dieu khien doan go giam toc va ve dich
// ==============================================================================
class FinalRun {
public:
  enum class Result : uint8_t { IN_PROGRESS = 0, DONE = 1, FAIL_ESTOP = 2 };

  void reset() {
    m_anchored = false;
    m_was_south = m_force_left = false;
    m_south_y0 = 0.0f;
    m_th = 0.0f;
    m_y = 0.0f;
    m_clean_mm = 0.0f;
    m_top_mm = 0.0f;
    m_e = m_psi = 0.0f;
    m_untrust_mm = 0.0f;
    m_last_trust_y = -1.0f;
    m_v_ref = 0.0f;
    m_t_s = 0.0f;
    m_stall_s = 0.0f;
    m_open_ticks = 0;
  }
  bool isAnchored() const { return m_anchored; }
  bool forceLeft() const { return m_anchored && m_force_left; }
  float getY() const { return m_y; }
  float getThetaDeg() const { return m_th * 57.29578f; }
  float getLatErr() const { return m_e; }
  float getVBump() const { return m_v_bump; }
  void setVBumpRaw(float v) { m_v_bump = v; }
  void setVBump(float v) { m_v_bump = constrain(v, 0.25f, 0.50f); }

  // Goi moi nhip khi RUNNING / OBSTACLE_AVOID. Tra ve true khi da vao doan cuoi.
  bool track(float ds_L, float ds_R, float line_err, uint8_t active, bool running,
             bool gap_ok, float gap_d, bool inv_ok, float inv_d, float total_d) {
    float ds = 0.5f * (ds_L + ds_R);
    m_th += (ds_L - ds_R) / YAW_TRACK_MM; // + = re phai
    bool clean = running && active >= 1 && active <= 3 && fabsf(line_err) < 650.0f;
    float ds_pos = (ds > 0.0f) ? ds : 0.0f;
    if (clean) {
      m_clean_mm += ds_pos;
      m_top_mm += ds_pos;
    } else {
      m_clean_mm = 0.0f;
      m_top_mm -= 2.0f * ds_pos; // vach nhanh chu T/S chi lam gian doan ngan
      if (m_top_mm < 0.0f || !running)
        m_top_mm = 0.0f;
    }
    if (!m_anchored) {
      bool in_top_win =
          (gap_ok && gap_d > FR_TOP_GAP_MIN_MM && gap_d < FR_TOP_GAP_MAX_MM) ||
          (!gap_ok && inv_ok && inv_d > FR_TOP_INV_MIN_MM &&
           inv_d < FR_TOP_INV_MAX_MM);
      if (!in_top_win) {
        m_top_mm = 0.0f;
        m_th = 0.0f;
      } else if (m_top_mm >= FR_TOP_STRAIGHT_MM && m_clean_mm > 60.0f) {
        m_anchored = true;
        m_th = 0.0f; // 0 = huong doc canh tren HUST (sang trai sa ban)
        m_y = 0.0f;
      } else if (m_clean_mm > 60.0f) {
        m_th *= (1.0f - fminf(0.5f, ds_pos / 50.0f));
      }
      // Du phong: khong chot duoc canh tren -> doan thang > 760 mm sau 16.5 m chi co doan cuoi
      if (!m_anchored && total_d > 16500.0f && m_top_mm >= 0.0f) {
        m_fallback_mm = clean ? m_fallback_mm + ds_pos : 0.0f;
        if (m_fallback_mm > 760.0f) {
          m_y = FR_ENTER_Y_MM + 60.0f;
          return enter();
        }
      } else {
        m_fallback_mm = 0.0f;
      }
      return false;
    }
    // Trong HUST moi canh deu vuong goc -> keo goc ve boi so 90 do khi dang bam thang
    m_y += -ds * sinf(m_th); // re TRAI (th = -90) = di xuong Finish
    if (m_clean_mm > 70.0f) {
      constexpr float HALF_PI_F = 1.5707963f;
      float near90 = roundf(m_th / HALF_PI_F) * HALF_PI_F;
      m_th += (near90 - m_th) * fminf(0.5f, ds_pos / 45.0f);
    }
    float sdown = -sinf(m_th);
    // [V6-2] Tuyen DUOI chu HUST cham doan cuoi tai chu T o day chu H: bat buoc re TRAI.
    // Phan biet voi goc (502) bang do dai canh di xuong ngay truoc do (283 mm, khong phai 700).
    bool south = sdown > 0.80f, west = cosf(m_th) > 0.72f;
    if (south && !m_was_south)
      m_south_y0 = m_y;
    m_was_south = south || (m_was_south && !west && sdown > 0.3f);
    m_force_left = west && m_y > 600.0f && m_y < 830.0f && m_south_y0 > 230.0f;
    if (m_y > FR_ENTER_Y_MM && sdown > 0.90f && clean)
      return enter();
    return false;
  }
  // Test rieng: dat xe tren doan thang cuoi, truoc go
  void forceEnter(float y_mm) {
    reset();
    m_anchored = true;
    m_y = y_mm;
    enter();
  }

  Result update(float ds_L, float ds_R, float vL, float vR, float dt,
                const uint16_t n[8], float &out_vL, float &out_vR) {
    float ds = 0.5f * (ds_L + ds_R);
    float dth = (ds_L - ds_R) / YAW_TRACK_MM;
    m_t_s += dt;
    m_y += ds * cosf(m_psi);
    // --- Bo quan sat: e = lech ngang truc banh (mm, + = xe lech phai), psi (rad, + = mui lech phai)
    m_psi += dth;
    m_e += ds * sinf(m_psi);
    m_e = constrain(m_e, -60.0f, 60.0f);
    m_psi = constrain(m_psi, -0.6f, 0.6f);
    float p_mm = 0.0f;
    bool narrow = readNarrow(n, p_mm); // vi tri line so voi tam thanh (mm, + = ben phai)
    m_untrust_mm += fabsf(ds);
    if (narrow) {
      float pred = -(m_e + SENSOR_BAR_LENGTH_MM * sinf(m_psi));
      float nu = p_mm - pred;
      float gate = 9.0f + 0.25f * m_untrust_mm;
      if (gate > 40.0f)
        gate = 40.0f;
      if (fabsf(nu) < gate) {
        m_open_ticks = 0;
        m_e -= 0.030f * nu;
        m_psi -= 0.00042f * nu;
        m_untrust_mm = 0.0f;
        m_last_trust_y = m_y;
      } else if (++m_open_ticks > 25) { // line ro rang lech xa du doan 25 ms -> tin line
        m_open_ticks = 0;
        m_e = constrain(-p_mm - SENSOR_BAR_LENGTH_MM * sinf(m_psi), -60.0f,
                        60.0f);
        m_untrust_mm = 0.0f;
        m_last_trust_y = m_y;
      }
    } else {
      m_open_ticks = 0;
    }
    // --- Dieu kien dung
    float lost = m_y - m_last_trust_y;
    float remain = 1e6f;
    if (m_last_trust_y > FR_BUMP_LAST_Y_MM + 90.0f)
      remain = FR_STOP_AFTER_LOST_MM - lost;
    else if (lost > 120.0f) // mat line tu trong vung go: chi con cach dua vao encoder
      remain = (FR_LINE_END_Y_MM + FR_STOP_AFTER_LOST_MM) - m_y;
    if (remain <= 2.0f)
      return finish(out_vL, out_vR, Result::DONE);
    // --- Bieu do toc do
    float v_t;
    if (m_y < FR_SLOW_Y_MM)
      v_t = sqrtf(m_v_bump * m_v_bump +
                  2.0f * FR_BRAKE_MPS2 * (FR_SLOW_Y_MM - m_y) * 0.001f);
    else if (m_y < FR_BUMP_EXIT_Y_MM)
      v_t = m_v_bump;
    else
      v_t = FR_V_AFTER;
    if (lost > 25.0f && remain < 400.0f)
      v_t = fminf(v_t, sqrtf(0.10f * 0.10f + 2.0f * 0.75f * remain * 0.001f));
    else if (lost > 130.0f)
      v_t = fminf(v_t, 0.30f);
    if (v_t < m_v_ref)
      m_v_ref = v_t;
    else
      m_v_ref = fminf(v_t, m_v_ref + FR_ACCEL_MPS2 * dt);
    // --- Lai: dua e, psi ve 0 (tat dan toi han voi do dai lambda)
    constexpr float LAM = FR_KPSI_LAMBDA_MM;
    float psi_d = -constrain(m_e / (2.0f * LAM), -0.60f, 0.60f);
    float kap = 2.0f * (psi_d - m_psi) / LAM; // 1/mm
    kap = constrain(kap, -0.0090f, 0.0090f);
    float dv = m_v_ref * kap * 0.5f * YAW_TRACK_MM;
    out_vL = m_v_ref + dv;
    out_vR = m_v_ref - dv;
    // --- Ket cung (khong nhuc nhich 2.5 s) -> dung an toan
    m_stall_s = (fabsf(vL) + fabsf(vR) < 0.03f) ? m_stall_s + dt : 0.0f;
    if (m_stall_s > 2.5f || m_t_s > 15.0f)
      return finish(out_vL, out_vR, Result::FAIL_ESTOP);
    return Result::IN_PROGRESS;
  }
  void setPose(float y, float th) { // RouteRun tra lai quyen: giu nguyen dinh vi
    m_anchored = true;
    m_y = y;
    m_th = th;
    m_clean_mm = 0.0f;
  }
  void seedFull(float v0, float e, float psi) {
    m_v_ref = v0;
    m_e = constrain(e, -60.0f, 60.0f);
    m_psi = constrain(psi, -0.6f, 0.6f);
  }
  static bool readLine(const uint16_t n[8], float &p_mm) { return readNarrow(n, p_mm); }
  void seed(float v0, float line_pos_units) {
    m_v_ref = v0;
    m_e = -line_pos_units * SENSOR_PITCH_MM * 0.001f;
    m_psi = 0.0f;
  }

private:
  bool enter() {
    m_untrust_mm = 0.0f;
    m_last_trust_y = m_y;
    m_open_ticks = 0;
    m_t_s = m_stall_s = 0.0f;
    return true;
  }
  Result finish(float &l, float &r, Result res) {
    l = r = 0.0f;
    return res;
  }
  // Chi tin khi thay DUNG 1 vet line hep, nen xung quanh trang. Go giam toc, bong, mat bi
  // nhac cao deu lam nhieu mat cung doi muc -> khong tin, chay bang encoder.
  static bool readNarrow(const uint16_t n[8], float &p_mm) {
    static const float X_MM[8] = {-42, -30, -18, -6, 6, 18, 30, 42};
    int pk = 0;
    uint16_t lo = 1000;
    for (int i = 0; i < 8; ++i) {
      if (n[i] > n[pk])
        pk = i;
      if (n[i] < lo)
        lo = n[i];
    }
    if (n[pk] < 380 || lo > 330)
      return false;
    uint16_t th = (uint16_t)((n[pk] + lo) / 2);
    float sw = 0, sx = 0;
    int cnt = 0;
    for (int i = 0; i < 8; ++i) {
      if (n[i] > th) {
        if (abs(i - pk) > 2)
          return false;
        cnt++;
      }
      if (abs(i - pk) <= 2 && n[i] > lo + 60) {
        float w = (float)(n[i] - lo);
        sw += w;
        sx += w * X_MM[i];
      }
    }
    if (cnt < 1 || cnt > 3 || sw < 1.0f)
      return false;
    p_mm = sx / sw;
    return true;
  }
  bool m_anchored = false, m_was_south = false, m_force_left = false;
  float m_south_y0 = 0;
  float m_th = 0, m_y = 0, m_clean_mm = 0, m_top_mm = 0, m_fallback_mm = 0;
  float m_e = 0, m_psi = 0, m_untrust_mm = 0, m_last_trust_y = -1, m_v_ref = 0,
        m_t_s = 0, m_stall_s = 0;
  float m_v_bump = FR_V_BUMP_DEFAULT;
  int m_open_ticks = 0;
};

// ==============================================================================
// [V6-3] Ne vat can Ø30 dat BAT KY cho nao tren Compa (doan cheo hoac vong R218).
// Be mui -> chay song song cach line CB_OFFSET -> qua vat thi hoi tu ve line
// THEO DUNG HUONG duong di (biet truoc hinh hoc cheo + R218), nen khong bi nhap nguoc
// chieu vao vong tron nhu kieu "xien vao roi tim line".
// Dau doan cheo: ne ben PHAI (ben trai co line nhieu). Gan/tren R218 (vong re TRAI): ne
// ben TRAI = di tat trong long vong tron, vua ngan vua khong ra khoi mep sa ban.
// Tren cung tron ToF nhin thang theo tiep tuyen nen KHONG the thay vat can: neu het doan
// cheo ma chua gap vat thi vat chi co the nam tren cung -> beginBlindArc() cat thang
// trong long vong sang tiep tuyen ra, vat o dau tren cung cung khong cham.
// Khung: x doc doan cheo (mm, trung voi gapD cua hang mat), y = ben trai, goc + = re phai.
// ==============================================================================
class CompaBypass {
public:
  enum class Result : uint8_t { IN_PROGRESS = 0, DONE = 1 };
  void beginBlindArc(float gap_d, float line_pos, float v_now) {
    begin(gap_d, line_pos, 300.0f, v_now);
    m_dir = -1.0f;
    m_s_obs = 0.0f;
    m_blind = true;
  }
  // [V6.2] v_now: toc do luc kich. Du xa -> luon ra em (khong dao banh nen khong truot).
  void begin(float gap_d, float line_pos, float tof_mm, float v_now) {
    float s = gap_d, sx, sy, h;
    pointAt(s, sx, sy, h);
    if (s > CB_ARC_START_MM) { // dang bam cung: truc xe tre huong so voi hang mat
      float k = constrain((s - CB_ARC_START_MM) / 120.0f, 0.0f, 1.0f);
      h += k * asinf(SENSOR_BAR_LENGTH_MM / CB_ARC_R_MM);
    }
    m_th = h;
    float off = line_pos * SENSOR_PITCH_MM * 0.001f; // + = line ben phai xe
    m_x = sx - SENSOR_BAR_LENGTH_MM * cosf(h) + off * sinf(h);
    m_y = sy + SENSOR_BAR_LENGTH_MM * sinf(h) + off * cosf(h);
    m_s = s - SENSOR_BAR_LENGTH_MM;
    eval(m_e, m_psi);
    m_s_obs = m_s + CB_TOF_AHEAD_MM + tof_mm;
    m_dir = (m_s_obs > CB_LEFT_FROM_MM) ? -1.0f : 1.0f;
    m_roll = tof_mm >= CB_ROLL_MIN_TOF_MM;
    m_pivot = true;
    m_kap = 0.0f;
    m_out_seen = true;
    m_blind = m_chord = false;
    m_v = m_roll ? fmaxf(v_now, 0.35f) : 0.0f;
    m_t = 0.0f;
    m_ok_mm = 0.0f;
    m_unseen = 0.0f;
    m_seen_ticks = 0;
    m_since = 0.0f;
    m_side = -m_dir;
    m_thc = 0.0f;
    m_last_p = 0.0f;
  }
  bool isBlind() const { return m_blind; }
  float getGap() const { return m_s + SENSOR_BAR_LENGTH_MM; }
  float getLastPos() const { return m_last_p * 1000.0f / SENSOR_PITCH_MM; }

  Result update(float ds_L, float ds_R, float dt, const uint16_t n[8], float &out_vL,
                float &out_vR, float &out_ds) {
    float ds = 0.5f * (ds_L + ds_R), dth = (ds_L - ds_R) / YAW_TRACK_MM;
    float hm = m_th + 0.5f * dth;
    m_x += ds * cosf(hm);
    m_y -= ds * sinf(hm);
    m_th += dth;
    m_t += dt;
    float s0 = m_s;
    eval(m_e, m_psi);
    out_ds = m_s - s0;

    // [V6.2] Khi vach con nam duoi hang mat: do goc quay THAT bang mat doc. Log that: luc be
    // mui encoder bao 44 do nhung xe moi quay 26 do (banh truot) -> tuong da tranh du xa.
    if (m_out_seen && !m_chord && m_s < m_s_obs && m_s > CB_FORK_CLEAR_MM) {
      float q = 0.0f;
      if (centroid(n, q) && fabsf(q) < 37.0f) {
        float nu = lineResidual(q);
        if (fabsf(nu) < 40.0f)
          m_th -= 0.05f * nu / SENSOR_BAR_LENGTH_MM;
      } else if (fabsf(m_psi) > 0.30f) {
        m_out_seen = false;
      }
    }
    if (m_pivot && m_roll) {
      m_kap += constrain(m_dir * CB_ROLL_KAP - m_kap, -CB_KAP_RATE * dt, CB_KAP_RATE * dt);
      m_v += constrain(CB_ROLL_V - m_v, -3.0f * dt, 2.0f * dt);
      float dv = m_v * m_kap * 0.5f * YAW_TRACK_MM;
      out_vL = m_v + dv;
      out_vR = m_v - dv;
      if (m_dir * m_psi > 0.80f || m_t > 1.0f) {
        m_pivot = false;
        if (m_blind)
          startChord();
      }
      return Result::IN_PROGRESS;
    }
    if (m_pivot) {
      out_vL = OBSTACLE_PIVOT_OUT_VEL_MPS + m_dir * OBSTACLE_PIVOT_OUT_DIFF_MPS;
      out_vR = OBSTACLE_PIVOT_OUT_VEL_MPS - m_dir * OBSTACLE_PIVOT_OUT_DIFF_MPS;
      if (m_dir * m_psi > CB_PIVOT_DEG * 0.01745329f || m_t > 0.60f) {
        m_pivot = false;
        if (m_blind)
          startChord();
      }
      return Result::IN_PROGRESS;
    }
    if (m_chord) {
      const float fe = CB_ARC_LEN_MM / CB_ARC_R_MM;
      float dx = m_x - m_jx, dy = m_y - m_jy;
      float to_exit = -(dx * sinf(fe) - dy * cosf(fe)); // cach tiep tuyen ra (ben trong vong)
      // Hang mat cat ngang tiep tuyen ra -> biet chinh xac con cach bao nhieu
      int hits = 0;
      for (int i = 0; i < 8; ++i)
        hits += (n[i] > 450) ? 1 : 0;
      float eye_to_exit = to_exit - SENSOR_BAR_LENGTH_MM * sinf(fe + m_th + 0.0f);
      if (hits >= 4 && fabsf(eye_to_exit) < 75.0f) {
        m_x += eye_to_exit * sinf(fe);
        m_y -= eye_to_exit * cosf(fe);
        to_exit = 0.0f;
      }
      if (to_exit < CB_JOIN_TURN_MM || m_t > 2.5f) {
        m_chord = false;
        m_s = CB_ARC_START_MM + CB_ARC_LEN_MM + 1.0f; // tu day bam tiep tuyen ra
        m_s_obs = 0.0f;
        eval(m_e, m_psi);
      } else {
        float e = -dx * sinf(m_ch) - dy * cosf(m_ch);
        float psi = wrapPi(m_th - m_ch);
        float kap = constrain(-(e / (90.0f * 90.0f) + 2.0f * psi / 90.0f), -0.015f, 0.015f);
        m_v = fminf(CB_V, m_v + 4.0f * dt);
        float dv = m_v * kap * 0.5f * YAW_TRACK_MM;
        out_vL = m_v + dv;
        out_vR = m_v - dv;
        out_ds = fmaxf(ds, 0.0f);
        return Result::IN_PROGRESS;
      }
    }
    bool back = m_s > m_s_obs + CB_CLEAR_MM;
    float e_ref = back ? 0.0f : m_dir * CB_OFFSET_MM;
    if (back && m_since > 200.0f) { // mat dau line: luon qua lai, bien do tang dan
      int k = (int)((m_since - 200.0f) / 190.0f);
      e_ref = ((k & 1) ? -1.0f : 1.0f) * m_side * ((k < 1) ? 50.0f : 85.0f);
      if (m_seen_ticks == 0 && m_since > 560.0f && !m_blind) // [V6.4] van chua thay: cat han qua
        e_ref = -m_dir * 170.0f;
    }
    float p = 0.0f;
    bool seen = back && centroid(n, p);
    if (back) {
      m_unseen += fabsf(ds);
      m_since += fabsf(ds);
    }
    if (seen) {
      m_side = (p > 0.0f) ? 1.0f : -1.0f;
      // hang mat: vi tri line du kien so voi vi tri doc duoc
      float save_s = m_s, e1, psi1;
      float ax = m_x, ay = m_y;
      m_x += SENSOR_BAR_LENGTH_MM * cosf(m_th);
      m_y -= SENSOR_BAR_LENGTH_MM * sinf(m_th);
      eval(e1, psi1);
      m_x = ax;
      m_y = ay;
      m_s = save_s;
      if (fabsf(psi1) < 1.0f) {
        float nu = p + e1 / cosf(psi1);
        if (fabsf(nu) < 30.0f + 0.25f * m_unseen) {
          // lan dau gap lai line: tin line manh (sai so tich luy khi xoay/truot banh)
          float k = (m_seen_ticks < 25) ? 0.12f : 0.03f, h = m_th - psi1;
          float kth = (m_seen_ticks < 25) ? 0.00012f : 0.00008f;
          m_since = 0.0f;
          if (m_seen_ticks < 1000)
            m_seen_ticks++;
          m_x -= k * nu * -sinf(h);
          m_y -= k * nu * -cosf(h);
          float dc = constrain(-kth * nu, -0.14f - m_thc, 0.14f - m_thc);
          m_thc += dc;
          m_th += dc;
          m_last_p = p;
          if (fabsf(p) < 20.0f && fabsf(m_psi) < 0.30f)
            m_ok_mm += fabsf(ds);
          else
            m_ok_mm = 0.0f;
        }
      }
    }
    if (m_ok_mm > 25.0f || m_unseen > 1000.0f || m_t > 4.0f)
      return Result::DONE;

    float k_path = (m_s > CB_ARC_START_MM - CB_PREVIEW_MM &&
                    m_s < CB_ARC_START_MM + CB_ARC_LEN_MM - CB_PREVIEW_MM)
                       ? -1.0f / (CB_ARC_R_MM + constrain(m_e, -140.0f, 140.0f))
                       : 0.0f;
    float psi_ref = constrain((e_ref - m_e) / CB_LEAD_MM, 
                              (m_dir > 0.0f) ? -CB_IN_RAD : -CB_OUT_RAD,
                              (m_dir > 0.0f) ? CB_OUT_RAD : CB_IN_RAD);
    float kap = constrain(k_path + (psi_ref - m_psi) / CB_KPSI_MM, -0.0180f, 0.0180f);
    m_kap += constrain(kap - m_kap, -CB_KAP_RATE * dt, CB_KAP_RATE * dt);
    kap = m_kap;
    float v_t = CB_V;
    float ak = fabsf(kap);
    if (ak > 0.004f)
      v_t = fminf(v_t, sqrtf(CB_ALAT / (ak * 1000.0f)));
    m_v = (v_t < m_v) ? fmaxf(v_t, m_v - 5.0f * dt) : fminf(v_t, m_v + 4.0f * dt);
    float dv = m_v * kap * 0.5f * YAW_TRACK_MM;
    out_vL = m_v + dv;
    out_vR = m_v - dv;
    return Result::IN_PROGRESS;
  }

  void startChord() { // ngam thang toi diem nhap tren tiep tuyen ra
    m_chord = true;
    pointAt(CB_ARC_START_MM + CB_ARC_LEN_MM + CB_JOIN_MM, m_jx, m_jy, m_ch);
    m_ch = atan2f(-(m_jy - m_y), m_jx - m_x);
  }
  // Lech giua vi tri vach doc duoc (q, mm) va vi tri du kien theo dinh vi
  float lineResidual(float q) {
    float save_s = m_s, ax = m_x, ay = m_y, e1, psi1;
    m_x += SENSOR_BAR_LENGTH_MM * cosf(m_th);
    m_y -= SENSOR_BAR_LENGTH_MM * sinf(m_th);
    eval(e1, psi1);
    m_x = ax;
    m_y = ay;
    m_s = save_s;
    return q + e1 / fmaxf(cosf(psi1), 0.5f);
  }
  // Tam vet den tren hang mat (mm, + = ben phai). Chap nhan cat xien toi ~50 do.
  static bool centroid(const uint16_t n[8], float &p) {
    float w = 0.0f, sum = 0.0f;
    int first = -1, last = -1;
    for (int i = 0; i < 8; ++i) {
      if (n[i] < 250)
        continue;
      if (first < 0)
        first = i;
      last = i;
      w += (float)n[i];
      sum += (float)n[i] * ((float)i - 3.5f) * SENSOR_PITCH_MM;
    }
    if (first < 0 || last - first > 3)
      return false;
    p = sum / w;
    return true;
  }

private:
  static float wrapPi(float a) {
    while (a > 3.14159265f)
      a -= 6.28318531f;
    while (a < -3.14159265f)
      a += 6.28318531f;
    return a;
  }
  static void pointAt(float s, float &x, float &y, float &h) {
    const float R = CB_ARC_R_MM, X = CB_ARC_START_MM, fe = CB_ARC_LEN_MM / CB_ARC_R_MM;
    if (s <= X) {
      x = s;
      y = 0.0f;
      h = 0.0f;
      return;
    }
    float f = fminf((s - X) / R, fe);
    x = X + R * sinf(f);
    y = R - R * cosf(f);
    h = -f;
    float r = s - X - CB_ARC_LEN_MM;
    if (r > 0.0f) {
      x += r * cosf(fe);
      y += r * sinf(fe);
    }
  }
  void eval(float &e, float &psi) {
    const float R = CB_ARC_R_MM, X = CB_ARC_START_MM, fe = CB_ARC_LEN_MM / CB_ARC_R_MM;
    if (m_s < X + 0.45f * CB_ARC_LEN_MM && m_x <= X) {
      m_s = m_x;
      e = -m_y;
      psi = wrapPi(m_th);
      return;
    }
    float dx = m_x - X, dy = R - m_y, f = atan2f(dx, dy);
    float ex, ey, eh;
    pointAt(X + CB_ARC_LEN_MM, ex, ey, eh);
    float r = (m_x - ex) * cosf(fe) + (m_y - ey) * sinf(fe);
    if (m_s > X + CB_ARC_LEN_MM + 0.5f || (r > 0.0f && m_s > X + 0.45f * CB_ARC_LEN_MM)) {
      m_s = X + CB_ARC_LEN_MM + fmaxf(r, 1.0f);
      e = (m_x - ex) * sinf(fe) - (m_y - ey) * cosf(fe);
      psi = wrapPi(m_th + fe);
      return;
    }
    m_s = X + R * constrain(f, 0.0f, fe);
    e = sqrtf(dx * dx + dy * dy) - R;
    psi = wrapPi(m_th + f);
  }
  bool m_pivot = false, m_blind = false, m_chord = false, m_roll = false, m_out_seen = true;
  float m_kap = 0.0f;
  float m_jx = 0, m_jy = 0, m_ch = 0;
  float m_dir = 1.0f;
  int m_seen_ticks = 0;
  float m_since = 0, m_side = 1.0f, m_thc = 0;
  float m_x = 0, m_y = 0, m_th = 0, m_s = 0, m_e = 0, m_psi = 0, m_s_obs = 0, m_v = 0,
        m_t = 0, m_ok_mm = 0, m_unseen = 0, m_last_p = 0;
};

// ==============================================================================
// [V6-1] DUONG DO qua chu HUST. He toa do (mm): goc = tuong U|S giao thanh tren,
// X duong = sang TRAI sa ban, Y duong = xuong Finish; goc 0 = huong +X, + = re phai.
// ==============================================================================
class RouteRun {
public:
  enum class Result : uint8_t { IN_PROGRESS = 0, TO_FINAL = 1, LOST = 2 };
  RouteRun() { build(); }
  void reset() {
    m_t_branch_gap = -1.0f;
    m_scale = 1.0f;
    m_kap = 0.0f;
    m_hit = 0;
    m_i = 0;
    m_x = m_y = m_th = 0.0f;
    m_e = m_psi = 0.0f;
    m_untrust = 0.0f;
    m_v = 0.0f;
    m_done_len = 0.0f;
    m_t = 0.0f;
  }
  float getY() const { return m_y; }
  float getTheta() const { return m_th; }
  float getLatErr() const { return m_e; }
  float getHdgErr() const { return m_psi; }
  float getProgress() const { return m_done_len; }

  // Goi moi nhip khi dang do line tren thanh ngang tren. true = mat doc vua cham tuong U|S
  bool watchTopBar(bool on_bar, float gap_d, float th_deg, float v,
                   const uint16_t n[8], float line_pos, float &out_cap) {
    out_cap = 9.0f;
    bool branch = n[1] > 450 && n[2] > 450 && n[6] < 300 && n[7] < 300 &&
                  (n[3] > 350 || n[4] > 350);
    m_hit = branch ? (uint8_t)(m_hit < 200 ? m_hit + 1 : 200) : 0;
    if (gap_d > FR_TOP_GAP_MIN_MM && gap_d < RR_T_BRANCH_GAP_MAX_MM && m_hit == 2)
      m_t_branch_gap = gap_d; // nhanh sau cung truoc moc = than chu T (nhanh dau la cho nhap)
    if (!on_bar || gap_d < RR_T_BRANCH_GAP_MAX_MM)
      return false;
    // Du kien vi tri tuong U|S: chac nhat la tinh tu nhanh xuong cua chu T
    float to_wall = (m_t_branch_gap > 0.0f)
                        ? (m_t_branch_gap + RR_T_TO_US_MM - gap_d)
                        : (RR_US_GAP_MIN_MM - gap_d);
    if (to_wall > -350.0f) {
      float rem = fmaxf(0.0f, to_wall - 120.0f);
      out_cap = sqrtf(RR_V_ENTER * RR_V_ENTER + 2.0f * RR_BRAKE * rem * 0.001f);
    }
    if (m_hit != 2)
      return false;
    // Sau than chu T, nhanh trai dau tien tren thanh tren chinh la tuong U|S
    float since_t = gap_d - m_t_branch_gap;
    bool ok = (m_t_branch_gap > 0.0f) ? (since_t > 950.0f)
                                      : (gap_d > RR_US_GAP_MIN_MM - 60.0f);
    // Than T -> tuong U|S tren sa ban la 1130 mm: tu do ra he so quang duong cua encoder
    m_scale = (m_t_branch_gap > 0.0f && since_t > 1080.0f && since_t < 1190.0f)
                  ? constrain(RR_T_TO_US_MM / since_t, 0.955f, 1.04f)
                  : 1.0f;
    if (!ok || fabsf(th_deg) > 14.0f)
      return false;
    m_i = 0;
    m_x = -(SENSOR_BAR_LENGTH_MM + 13.0f) + v * 5.0f; // tre loc trung vi + 2 nhip
    m_y = line_pos * SENSOR_PITCH_MM * 0.001f * 0.6f;
    m_th = th_deg * 0.01745329f;
    m_v = v;
    m_untrust = 0.0f;
    m_done_len = 0.0f;
    m_t = 0.0f;
    return true;
  }

  Result update(float ds_L, float ds_R, float dt, const uint16_t n[8], float &out_vL,
                float &out_vR) {
    float ds = 0.5f * (ds_L + ds_R) * m_scale;
    float dth = (ds_L - ds_R) / YAW_TRACK_MM;
    float hm = m_th + 0.5f * dth;
    m_x += ds * cosf(hm);
    m_y -= ds * sinf(hm);
    m_th += dth;
    m_t += dt;
    m_untrust += fabsf(ds);
    correctByLine(n);
    // --- vi tri tren quy dao
    float s = 0.0f;
    for (;;) {
      evalPrim(m_i, s, m_e, m_psi);
      if (s >= m_prim[m_i].len && m_i + 1 < N_PRIM) {
        m_i++;
        continue;
      }
      break;
    }
    m_done_len = m_prim[m_i].s0 + s;
    if (m_i == N_PRIM - 1 && m_y > FR_ENTER_Y_MM &&
        (m_untrust < 40.0f || m_y > 1050.0f))
      return Result::TO_FINAL;
    if (m_untrust > 430.0f || fabsf(m_e) > 75.0f || fabsf(m_psi) > 1.2f || m_t > 9.0f) {
      out_vL = out_vR = 0.25f;
      return Result::LOST;
    }
    // --- toc do: nhin truoc cac doan phia sau
    float v_t = m_prim[m_i].v;
    float ahead = m_prim[m_i].len - s;
    for (int j = m_i + 1; j < N_PRIM && ahead < 500.0f; ++j) {
      float vj = sqrtf(m_prim[j].v * m_prim[j].v + 2.0f * RR_BRAKE * ahead * 0.001f);
      if (vj < v_t)
        v_t = vj;
      ahead += m_prim[j].len;
    }
    m_v = (v_t < m_v) ? fmaxf(v_t, m_v - 4.0f * dt) : fminf(v_t, m_v + RR_ACCEL * dt);
    // --- do cong: tham chieu nhin truoc bu tre dong co + keo e, psi ve 0
    float look = s + m_v * RR_PREVIEW_S * 1000.0f;
    int k = m_i;
    while (look >= m_prim[k].len && k + 1 < N_PRIM) {
      look -= m_prim[k].len;
      k++;
    }
    // [V6.2] Ra khoi goc ma chua thay vach: xe truot ra NGOAI goc -> lan dan vao phia trong
    float e_ref = 0.0f;
    if (m_prim[m_i].kap == 0.0f && m_i > 0 && m_untrust > RR_SEEK_FROM_MM) {
      float side = (m_prim[m_i - 1].kap > 0.0f) ? 1.0f : -1.0f;
      e_ref = side * fminf(RR_SEEK_MAX_MM, (m_untrust - RR_SEEK_FROM_MM) * 0.5f);
    }
    float kap = m_prim[k].kap - ((m_e - e_ref) / (RR_LAMBDA_MM * RR_LAMBDA_MM) +
                                 2.0f * m_psi / RR_LAMBDA_MM);
    kap = constrain(kap, -0.024f, 0.024f);
    m_kap += constrain(kap - m_kap, -RR_KAP_RATE * dt, RR_KAP_RATE * dt);
    kap = m_kap;
    float dv = m_v * kap * 0.5f * YAW_TRACK_MM;
    out_vL = m_v + dv;
    out_vR = m_v - dv;
    return Result::IN_PROGRESS;
  }

private:
  struct Prim {
    float x, y, h, len, kap, v, s0;
  };
  static constexpr int N_NODE = 9, N_PRIM = 15;
  Prim m_prim[N_PRIM];
  float m_nx[N_NODE], m_ny[N_NODE];

  static float wrapPi(float a) {
    while (a > 3.14159265f)
      a -= 6.28318531f;
    while (a < -3.14159265f)
      a += 6.28318531f;
    return a;
  }
  void build() {
    static const float NX[N_NODE] = {-400, 0, 0, 724, 724, 1029, 1029, 1156, 1156};
    static const float NY[N_NODE] = {0, 0, 702, 702, 417, 417, 702, 702, 2308};
    static const float R[N_NODE] = {0, RR_R_BIG, RR_R_BIG, RR_R_BIG, RR_R_BIG,
                                    RR_R_BIG, RR_R_SMALL, RR_R_SMALL, 0};
    constexpr float HP = 1.57079633f;
    int k = 0;
    float px = NX[0], py = NY[0], s0 = 0.0f;
    for (int i = 0; i < N_NODE; ++i) {
      m_nx[i] = NX[i];
      m_ny[i] = NY[i];
    }
    for (int i = 0; i + 1 < N_NODE; ++i) {
      float dx = NX[i + 1] - NX[i], dy = NY[i + 1] - NY[i];
      float L = sqrtf(dx * dx + dy * dy), h = atan2f(-dy, dx);
      float ux = dx / L, uy = dy / L;
      float ex = NX[i + 1] - ux * R[i + 1], ey = NY[i + 1] - uy * R[i + 1];
      float len = (ex - px) * ux + (ey - py) * uy;
      m_prim[k++] = {px, py, h, len, 0.0f, RR_V_LINE, s0};
      s0 += len;
      if (i + 2 < N_NODE) {
        float h2 = atan2f(-(NY[i + 2] - NY[i + 1]), NX[i + 2] - NX[i + 1]);
        float turn = wrapPi(h2 - h);
        float r = R[i + 1];
        float v = (r < RR_R_BIG - 1.0f) ? RR_V_ARC_SMALL : RR_V_ARC_BIG;
        m_prim[k++] = {ex, ey, h, HP * r, ((turn > 0.0f) ? 1.0f : -1.0f) / r, v, s0};
        s0 += HP * r;
        px = NX[i + 1] + cosf(h2) * r;
        py = NY[i + 1] - sinf(h2) * r;
      }
    }
    // tien do tinh tu tuong U|S
    float base = m_prim[1].s0;
    for (int i = 0; i < N_PRIM; ++i)
      m_prim[i].s0 -= base;
  }
  void evalPrim(int i, float &s, float &e, float &psi) const {
    const Prim &p = m_prim[i];
    float dx = m_x - p.x, dy = m_y - p.y;
    float c = cosf(p.h), sn = sinf(p.h);
    if (p.kap == 0.0f) {
      s = dx * c - dy * sn;
      e = -dx * sn - dy * c; // + = xe lech sang phai
      psi = wrapPi(m_th - p.h);
      return;
    }
    float r = 1.0f / p.kap; // + = tam ben phai
    float cx = p.x - sn * r, cy = p.y - c * r;
    float vx = cx - m_x, vy = cy - m_y;
    float d = sqrtf(vx * vx + vy * vy) + 1e-3f;
    float sg = (r > 0.0f) ? 1.0f : -1.0f;
    float h = atan2f(-vx * sg / d, -vy * sg / d);
    s = wrapPi(h - p.h) * r;
    e = sg * (fabsf(r) - d);
    psi = wrapPi(m_th - h);
  }
  // Sua lech bang mat doc khi giua thanh cam bien nam tren 1 canh thang, xa goc
  void correctByLine(const uint16_t n[8]) {
    float p = 0.0f;
    if (!FinalRun::readLine(n, p) && !CompaBypass::centroid(n, p)) // ke ca khi chi mat bia thay
      return;
    float c = cosf(m_th), sn = sinf(m_th);
    float px = m_x + SENSOR_BAR_LENGTH_MM * c, py = m_y - SENSOR_BAR_LENGTH_MM * sn;
    for (int i = 0; i + 1 < N_NODE; ++i) {
      float dx = m_nx[i + 1] - m_nx[i], dy = m_ny[i + 1] - m_ny[i];
      float L = sqrtf(dx * dx + dy * dy), ux = dx / L, uy = dy / L;
      float along = (px - m_nx[i]) * ux + (py - m_ny[i]) * uy;
      if (along < 26.0f || along > L - 24.0f)
        continue;
      float h = atan2f(-dy, dx);
      float a = wrapPi(m_th - h);
      if (fabsf(a) > 0.65f)
        continue;
      // do lech phai cua tam thanh so voi canh, doi ra vi tri line doc theo thanh
      float sh = sinf(h), ch = cosf(h);
      float off = -(px - m_nx[i]) * sh - (py - m_ny[i]) * ch;
      if (fabsf(off) > 60.0f)
        continue;
      float nu = p + off / cosf(a);
      float gate = 14.0f + 0.25f * m_untrust;
      if (gate > 75.0f)
        gate = 75.0f;
      if (fabsf(nu) > gate)
        return;
      // cang lau khong thay line thi lan dau tin line cang manh
      float k1 = (m_untrust > 60.0f) ? 0.25f : 0.035f;
      m_x -= k1 * nu * (-sh);
      m_y -= k1 * nu * (-ch);
      m_th -= 0.00050f * nu;
      m_untrust = 0.0f;
      return;
    }
  }
  float m_scale = 1.0f, m_kap = 0.0f;
  float m_t_branch_gap = -1.0f;
  uint8_t m_hit = 0;
  int m_i = 0;
  float m_x = 0, m_y = 0, m_th = 0, m_e = 0, m_psi = 0, m_untrust = 0, m_v = 0,
        m_done_len = 0, m_t = 0;
};

class UIDisplay {
public:
  UIDisplay()
      : m_bat_voltage(10.0f), m_calib_state(HIGH), m_start_state(HIGH),
        m_mode_state(HIGH), m_last_debounce(0), m_start_press_ms(0),
        m_start_long_fired(false), m_wait_start_release(false),
        m_btn_calib(false), m_btn_start(false), m_btn_mode(false),
        m_mode_blink_count(0), m_mode_blink_start_ms(0) {}
  void init() {
    pinMode(PIN_BTN_CALIB, INPUT_PULLUP);
    pinMode(PIN_BTN_START, INPUT_PULLUP);
    pinMode(PIN_BTN_MODE, INPUT_PULLUP);
    if (PIN_LED >= 0) {
      pinMode((uint8_t)PIN_LED, OUTPUT);
      digitalWrite((uint8_t)PIN_LED, LOW);
    }
#if ENABLE_BAT_ADC
    pinMode(PIN_BAT_ADC, INPUT);
#endif
  }
  static void publishTelemetry(const RobotTelemetry &data) {
    portENTER_CRITICAL(&s_telem_mux);
    s_telem_snapshot = data;
    portEXIT_CRITICAL(&s_telem_mux);
  }
  static void fetchTelemetry(RobotTelemetry &out) {
    portENTER_CRITICAL(&s_telem_mux);
    out = s_telem_snapshot;
    portEXIT_CRITICAL(&s_telem_mux);
  }
  float updateBatteryVoltage() {
#if ENABLE_BAT_ADC
    uint32_t mv = analogReadMilliVolts(PIN_BAT_ADC);
    float v_inst = ((float)mv * 3.0f) * 0.001f;
    if (v_inst > 5.0f && v_inst < 14.0f) {
      portENTER_CRITICAL(&s_telem_mux);
      m_bat_voltage = 0.90f * m_bat_voltage + 0.10f * v_inst;
      portEXIT_CRITICAL(&s_telem_mux);
    }
#endif
    return getBatteryVoltage();
  }
  float getBatteryVoltage() const {
    portENTER_CRITICAL(&s_telem_mux);
    float v = m_bat_voltage;
    portEXIT_CRITICAL(&s_telem_mux);
    return v;
  }
  void triggerModeBlink(SpeedMode spd) {
    m_mode_blink_count = static_cast<uint8_t>(spd) + 1U;
    if (m_mode_blink_count < 1 || m_mode_blink_count > 4)
      m_mode_blink_count = 2;
    m_mode_blink_start_ms = millis();
  }
  void scanButtons(bool is_idle, bool allow_mode_btn = false) {
    uint32_t now = millis();
    if (now - m_last_debounce < 30)
      return;
    m_last_debounce = now;
    uint8_t c = digitalRead(PIN_BTN_CALIB), s = digitalRead(PIN_BTN_START),
            m = digitalRead(PIN_BTN_MODE);
    if (is_idle && m_calib_state == HIGH && c == LOW)
      m_btn_calib = true;
    if (!is_idle) {
      if (m_start_state == HIGH && s == LOW) {
        m_btn_start = true;
      }
      if (s == LOW)
        m_wait_start_release = true;
      m_start_long_fired = false;
    } else if (m_wait_start_release) {
      if (s == HIGH)
        m_wait_start_release = false;
      m_start_long_fired = false;
    } else {
      if (m_start_state == HIGH && s == LOW) {
        m_start_press_ms = now;
        m_start_long_fired = false;
      } else if (m_start_state == LOW && s == LOW) {
        if (!m_start_long_fired && (now - m_start_press_ms >= 900UL)) {
          m_start_long_fired = true;
          m_btn_calib = true;
        }
      } else if (m_start_state == LOW && s == HIGH) {
        if (!m_start_long_fired) {
          m_btn_start = true;
        }
        m_start_long_fired = false;
      }
    }
    if ((is_idle || allow_mode_btn) && m_mode_state == LOW && m == HIGH)
      m_btn_mode = true;
    m_calib_state = c;
    m_start_state = s;
    m_mode_state = m;
  }
  void updateStatusLed(RobotState state, SpeedMode spd, bool arming = false,
                       bool tof_near = false) {
    (void)spd;
    if (PIN_LED < 0)
      return;
    uint32_t now = millis();
    if (state == RobotState::OBSTACLE_AVOID) {
      m_mode_blink_count = 0;
      digitalWrite((uint8_t)PIN_LED, ((now / 60UL) % 2) ? HIGH : LOW);
    } else if (arming || state == RobotState::CALIBRATING) {
      m_mode_blink_count = 0;
      digitalWrite((uint8_t)PIN_LED, ((now / 90UL) % 2) ? HIGH : LOW);
    } else if (isStoppedState(state)) {
      if (m_mode_blink_count > 0) {
        const uint32_t step_ms = 200UL; // 200ms sang + 200ms tat moi phat
        uint32_t elapsed = now - m_mode_blink_start_ms;
        uint32_t total_ms = (uint32_t)m_mode_blink_count * (step_ms * 2UL);
        if (elapsed < total_ms) {
          digitalWrite((uint8_t)PIN_LED,
                       ((elapsed % (step_ms * 2UL)) < step_ms) ? HIGH : LOW);
          return;
        }
        m_mode_blink_count = 0;
      }
      uint8_t idle_level = (state == RobotState::EMERGENCY_STOP)
                               ? (((now / 250UL) % 2) ? HIGH : LOW)
                               : (tof_near ? HIGH : LOW);
      digitalWrite((uint8_t)PIN_LED, idle_level);
    } else {
      m_mode_blink_count = 0;
      digitalWrite((uint8_t)PIN_LED, HIGH);
    }
  }
  bool wasCalibPressed() {
    bool ev = m_btn_calib;
    m_btn_calib = false;
    return ev;
  }
  bool wasStartPressed() {
    bool ev = m_btn_start;
    m_btn_start = false;
    return ev;
  }
  bool wasModePressed() {
    bool ev = m_btn_mode;
    m_btn_mode = false;
    return ev;
  }
  void streamTelemetryCSV(const RobotTelemetry &telem) {
    Serial.printf(
        "CSV,%lu,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%.2f,%u,%d\n",
        (unsigned long)telem.loop_count, telem.total_dist_mm, telem.line_error,
        telem.v_base_cmd, telem.v_L_cmd, telem.v_R_cmd, telem.v_L_meas,
        telem.v_R_meas, (int)telem.pwm_L, (int)telem.pwm_R, telem.bat_voltage,
        (unsigned)telem.state, (int)telem.tof_dist_mm);
  }

private:
  float m_bat_voltage;
  uint8_t m_calib_state, m_start_state, m_mode_state;
  uint32_t m_last_debounce, m_start_press_ms;
  bool m_start_long_fired, m_wait_start_release;
  bool m_btn_calib, m_btn_start, m_btn_mode;
  uint8_t m_mode_blink_count;
  uint32_t m_mode_blink_start_ms;
};

static SensorArray g_sensor_array;
static MotorEncoder g_motor_encoder;
static CascadeController g_cascade_ctrl;
static StorageNVS g_storage_nvs;
static UIDisplay g_ui_display;
static TofSensor g_tof_sensor;
static CompaBypass g_bypass;
static uint8_t g_avoid_count = 0;
// [V6.3] Nen san cua ToF nhay 160..290 mm nen khong the chi so nguong. Vat can that: xe tien
// 1 mm thi so do giam ~1 mm (log luot 5, 7: do doc -0.6..-0.85). Chi xet khi xe dang di thang.
class ObsApproach {
public:
  void reset() { m_n = 0; m_near = 0; }
  bool feed(uint32_t stamp, float gap, float tof, float err) {
    if (stamp == m_stamp)
      return false;
    m_stamp = stamp;
    if (fabsf(err) > 900.0f || tof > 400.0f) {
      reset();
      return false;
    }
    if (m_n == N) {
      for (int i = 1; i < N; ++i) {
        m_g[i - 1] = m_g[i];
        m_d[i - 1] = m_d[i];
      }
      m_n--;
    }
    m_g[m_n] = gap;
    m_d[m_n++] = tof;
    m_near = (tof <= 132.0f) ? m_near + 1 : 0;
    if (m_near >= 2)
      return true;
    int k = 0;
    while (k < m_n && gap - m_g[k] > 95.0f)
      k++;
    int c = m_n - k;
    if (tof > 205.0f || c < 4 || gap - m_g[k] < 52.0f)
      return false;
    float mg = 0, md = 0, hi = 0, sxy = 0, sxx = 0;
    for (int i = k; i < m_n; ++i) {
      mg += m_g[i] / c;
      md += m_d[i] / c;
      hi = fmaxf(hi, m_d[i]);
    }
    for (int i = k; i < m_n; ++i) {
      sxy += (m_g[i] - mg) * (m_d[i] - md);
      sxx += (m_g[i] - mg) * (m_g[i] - mg);
    }
    float slope = sxy / fmaxf(sxx, 1.0f);
    if (slope > -0.55f || slope < -1.4f || tof > hi - 45.0f)
      return false;
    for (int i = k; i < m_n; ++i) // phai giam DEU: nen san nhay lung tung thi loai
      if (fabsf(m_d[i] - md - slope * (m_g[i] - mg)) > 8.0f)
        return false;
    return true;
  }

private:
  static constexpr int N = 16;
  float m_g[N], m_d[N];
  int m_n = 0, m_near = 0;
  uint32_t m_stamp = 0;
};
static ObsApproach g_obs_appr;
static int16_t g_avoid_min_tof = 9999, g_avoid_trig_mm = 0; // [V6.2] xac nhan vat can that
static FinalRun g_final_run;
static RouteRun g_route_run;
static YawCal g_yaw_cal;
static volatile bool g_red_route = true;
static int8_t g_zone_prof = 0;
static volatile bool g_req_final_test = false;

static volatile ObsGateMode g_obs_gate_mode =
#if !ENABLE_TOF_OBSTACLE_AVOID
    ObsGateMode::OFF;
#elif OBSTACLE_ONLY_ON_COMPA
    ObsGateMode::COMPA_ONLY;
#else
    ObsGateMode::ANYWHERE;
#endif
static bool g_live_tof = false;

static volatile RobotState g_sys_state = RobotState::IDLE;
static volatile SpeedMode g_speed_mode = DEFAULT_SPEED_MODE;
static SpeedMode g_pending_speed_mode = DEFAULT_SPEED_MODE;
static bool g_req_start_run = false;
static bool g_req_stop_run = false;
static bool g_req_calib = false;
static bool g_req_apply_mode = false;
static bool g_req_save_mode = false;
static bool g_req_log_mode = false;
static bool g_request_nvs_save = false;
static portMUX_TYPE s_ctrl_cmd_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_nvs_mux = portMUX_INITIALIZER_UNLOCKED;
static NVS_ConfigPacket s_nvs_snapshot = {};
static uint32_t g_calib_start_ms = 0;
static bool g_live_csv = false;
static bool g_fs_ok = false;
static bool g_request_log_save = false;
static volatile uint8_t g_log_result = 0;

// ================= [V6-5] HOP DEN GHI LUOT CHAY =================
#pragma pack(push, 1)
struct RunLogSample { // 32 byte
  uint16_t t2ms;      // thoi gian / 2 ms
  uint16_t dist_mm;   // quang duong encoder
  uint16_t route_mm;  // quang duong theo moc (xem anchor); trong FINAL_RUN = toa do Y
  int16_t pos;        // vi tri line
  int16_t vL, vR;     // mm/s do duoc
  int16_t cL, cR;     // mm/s lenh
  int16_t pwmL, pwmR;
  int16_t yaw_ddeg;   // goc encoder, 0.1 do, + = re phai
  uint16_t tof_mm;    // 9999 = khong thay
  uint32_t eyes;      // 8 mat, moi mat 4 bit (0..15), S0 o nibble thap
  uint8_t st;         // state_suggestion (4 bit thap) | so mat thay line (4 bit cao)
  uint8_t flags;      // getLogFlags()
  uint8_t zone;       // bit0 sprint, bit1-2 anchor, bit3 HUST da chot moc, bit4 dang ne vat
  uint8_t dt10us;     // chu ky vong dieu khien lon nhat giua 2 mau, don vi 20 us
};
struct RunLogHeader { // 96 byte
  uint32_t magic;
  uint16_t ver, sample_size;
  uint32_t uid;
  uint16_t run_id, count;
  uint8_t mode, result;
  uint16_t lost;      // so mau dau bi ghi de (luot qua dai)
  uint32_t total_ms;
  float dist_mm, v_bump;
  uint16_t adc_min[8], adc_max[8];
  char build[24];
  uint32_t reserved;
};
#pragma pack(pop)
static_assert(sizeof(RunLogSample) == 32, "RunLogSample must be 32 bytes");
static_assert(sizeof(RunLogHeader) == 92, "RunLogHeader must be 92 bytes");
constexpr uint32_t RUN_LOG_MAGIC = 0x35435248UL; // "HRC5"
constexpr uint16_t LOG_BLK_N = 256, LOG_BLK_MAX = 15; // 15 x 8 KB = 3840 mau = 76.8 s
constexpr uint16_t RUN_KEEP = 5;
static RunLogSample *g_log_blk[LOG_BLK_MAX] = {nullptr};
static uint16_t g_log_cap = 0, g_log_head = 0, g_log_count = 0, g_log_lost = 0;
static uint8_t g_log_div = 0;
static uint32_t g_run_start_ms = 0, g_log_last_ms = 0, g_last_run_id = 0;
static float g_log_yaw = 0.0f, g_log_cL = 0.0f, g_log_cR = 0.0f;
static uint32_t g_log_dt_max_us = 0;

static inline RunLogSample &logAt(uint16_t i) {
  return g_log_blk[i / LOG_BLK_N][i % LOG_BLK_N];
}

static void initRunLog() {
  for (uint16_t b = 0; b < LOG_BLK_MAX; ++b) {
    if (ESP.getFreeHeap() < 70000U) // chua lai RAM cho he thong + LittleFS
      break;
    g_log_blk[b] = static_cast<RunLogSample *>(malloc(LOG_BLK_N * sizeof(RunLogSample)));
    if (!g_log_blk[b])
      break;
    g_log_cap += LOG_BLK_N;
  }
  g_last_run_id = s_prefs.getUInt("runid", 0);
  if (g_fs_ok && LittleFS.exists("/runlog.bin"))
    LittleFS.remove("/runlog.bin"); // log dinh dang cu
  Serial.printf("[LOG] Hop den: %u mau (%.0f giay), Flash %s, luot gan nhat #%lu\n",
                (unsigned)g_log_cap, g_log_cap * 0.02f, g_fs_ok ? "OK" : "LOI",
                (unsigned long)g_last_run_id);
}

static void resetRunLog() {
  g_log_head = 0;
  g_log_count = 0;
  g_log_lost = 0;
  g_log_div = 0;
  g_log_yaw = 0.0f;
  g_log_cL = g_log_cR = 0.0f;
  g_log_dt_max_us = 0;
  g_run_start_ms = millis();
  g_log_last_ms = g_run_start_ms;
}

static void pushRunLog(float dist_mm, float inv_dist, const SensorEstimate &est,
                       float vL_mps, float vR_mps, int16_t pwmL, int16_t pwmR,
                       uint8_t flags, bool force = false) {
  if (g_log_cap == 0 || (!force && (++g_log_div < 20)))
    return;
  g_log_div = 0;
  auto i16 = [](float v) -> int16_t {
    return (int16_t)constrain((long)lroundf(v), -32000L, 32000L);
  };
  auto u16 = [](float v) -> uint16_t {
    return (uint16_t)constrain((long)lroundf(v), 0L, 65000L);
  };
  RunLogSample &s = logAt(g_log_head);
  g_log_last_ms = millis();
  s.t2ms = (uint16_t)((g_log_last_ms - g_run_start_ms) / 2U);
  s.dist_mm = u16(dist_mm);
  uint8_t anc;
  if (est.state_suggestion == RobotState::FINAL_RUN) {
    anc = 3;
    s.route_mm = u16(inv_dist);
  } else if (est.state_suggestion == RobotState::ROUTE_RUN) {
    anc = 3; // tien do tren duong do (mm) ke tu tuong U|S
    s.route_mm = u16(inv_dist);
  } else if (g_sensor_array.passedGapAfterInv()) {
    anc = 2;
    s.route_mm = u16(g_sensor_array.getRecentGapDist());
  } else if (g_sensor_array.passedInvZone()) {
    anc = 1;
    s.route_mm = u16(g_sensor_array.getRecentInvExitDist());
  } else {
    anc = 0;
    s.route_mm = u16(g_sensor_array.getTrackedDist());
  }
  s.pos = i16(est.line_pos);
  s.vL = i16(vL_mps * 1000.0f);
  s.vR = i16(vR_mps * 1000.0f);
  s.cL = i16(g_log_cL * 1000.0f);
  s.cR = i16(g_log_cR * 1000.0f);
  s.pwmL = pwmL;
  s.pwmR = pwmR;
  s.yaw_ddeg = i16(g_log_yaw * 572.95780f);
  TofSnapshot tof = {};
  g_tof_sensor.getSnapshot(tof);
  s.tof_mm = (tof.ready && tof.in_range) ? (uint16_t)tof.dist_mm : 9999;
  uint32_t eyes = 0;
  for (int i = 0; i < 8; ++i) {
    uint32_t e = (uint32_t)est.norm_filtered[i] / 63U;
    eyes |= (e > 15U ? 15U : e) << (4 * i);
  }
  s.eyes = eyes;
  s.st = (uint8_t)(((est.active_count & 0x0FU) << 4) |
                   ((uint8_t)est.state_suggestion & 0x0FU));
  s.flags = flags;
  s.zone = (uint8_t)((g_zone_prof == 1 ? 1U : 0U) | (anc << 1) |
                     (g_final_run.isAnchored() ? 8U : 0U) |
                     (est.state_suggestion == RobotState::OBSTACLE_AVOID ? 16U : 0U));
  uint32_t d20 = g_log_dt_max_us / 20U;
  s.dt10us = (uint8_t)(d20 > 255U ? 255U : d20);
  g_log_dt_max_us = 0;
  g_log_head = (uint16_t)((g_log_head + 1U) % g_log_cap);
  if (g_log_count < g_log_cap)
    g_log_count++;
  else if (g_log_lost < 65535)
    g_log_lost++;
}

static void runPath(char *buf, size_t n, uint32_t id) {
  snprintf(buf, n, "/run_%lu.bin", (unsigned long)id);
}

static void saveRunLogToFlash(RobotState result) {
  if (!g_fs_ok || g_log_count == 0 || (g_log_last_ms - g_run_start_ms) < 1500UL)
    return; // bam nham START roi dung ngay: khong luu de khoi mat luot cu
  char path[24];
  uint32_t id = g_last_run_id + 1;
  if (id >= RUN_KEEP) {
    runPath(path, sizeof(path), id - RUN_KEEP);
    if (LittleFS.exists(path))
      LittleFS.remove(path);
  }
  RunLogHeader h = {};
  h.magic = RUN_LOG_MAGIC;
  h.ver = 1;
  h.sample_size = sizeof(RunLogSample);
  h.uid = esp_random();
  h.run_id = (uint16_t)id;
  h.count = g_log_count;
  h.lost = g_log_lost;
  h.mode = static_cast<uint8_t>(g_speed_mode);
  h.result = static_cast<uint8_t>(result);
  h.total_ms = g_log_last_ms - g_run_start_ms;
  h.dist_mm = g_motor_encoder.getTotalDistance();
  h.v_bump = g_final_run.getVBump();
  g_sensor_array.getCalibration(h.adc_min, h.adc_max);
  snprintf(h.build, sizeof(h.build), "%s %s", __DATE__, __TIME__);
  runPath(path, sizeof(path), id);
  File f = LittleFS.open(path, "w");
  if (!f)
    return;
  bool ok = f.write(reinterpret_cast<const uint8_t *>(&h), sizeof(h)) == sizeof(h);
  uint16_t start = (g_log_count < g_log_cap) ? 0U : g_log_head;
  for (uint16_t i = 0; ok && i < g_log_count; ++i) {
    const RunLogSample &s = logAt((uint16_t)((start + i) % g_log_cap));
    ok = f.write(reinterpret_cast<const uint8_t *>(&s), sizeof(s)) == sizeof(s);
    if ((i & 31U) == 31U) {
      if (PIN_LED >= 0)
        digitalWrite((uint8_t)PIN_LED, ((i >> 5) & 1U) ? HIGH : LOW);
      delay(1);
    }
  }
  f.close();
  if (!ok) {
    LittleFS.remove(path);
    Serial.println("[LOG] LOI ghi Flash!");
    return;
  }
  g_last_run_id = id;
  s_prefs.putUInt("runid", id);
  if (PIN_LED >= 0)
    digitalWrite((uint8_t)PIN_LED, HIGH);
  delay(1000);
  Serial.printf("[LOG] Da luu luot #%lu: %u mau, %.1f giay\n", (unsigned long)id,
                (unsigned)h.count, h.total_ms * 0.001f);
}

static const char *resultName(uint8_t r) {
  if (r == (uint8_t)RobotState::FINISH_STOP)
    return "FINISH";
  if (r == (uint8_t)RobotState::EMERGENCY_STOP)
    return "ESTOP";
  return "DUNGTAY";
}

static bool openRun(uint32_t id, File &f, RunLogHeader &h) {
  char path[24];
  runPath(path, sizeof(path), id);
  if (!g_fs_ok || id == 0 || !LittleFS.exists(path))
    return false;
  f = LittleFS.open(path, "r");
  if (!f)
    return false;
  if (f.read(reinterpret_cast<uint8_t *>(&h), sizeof(h)) != sizeof(h) ||
      h.magic != RUN_LOG_MAGIC || h.sample_size != sizeof(RunLogSample)) {
    f.close();
    return false;
  }
  return true;
}

static void listRuns() {
  Serial.println("=== RUNS_START ===");
  uint32_t lo = (g_last_run_id >= RUN_KEEP) ? g_last_run_id - RUN_KEEP + 1 : 1;
  for (uint32_t id = lo; id <= g_last_run_id; ++id) {
    File f;
    RunLogHeader h = {};
    if (!openRun(id, f, h))
      continue;
    f.close();
    Serial.printf("RUN,%lu,%08lX,%s,%s,%.2f,%.0f,%u\n", (unsigned long)id,
                  (unsigned long)h.uid, SPEED_PROFILES[h.mode & 3U].name,
                  resultName(h.result), h.total_ms * 0.001f, h.dist_mm,
                  (unsigned)h.count);
  }
  Serial.println("=== RUNS_END ===");
}

static void dumpRun(uint32_t id) {
  File f;
  RunLogHeader h = {};
  if (id == 0)
    id = g_last_run_id;
  if (!openRun(id, f, h)) {
    Serial.println("=== DUMP_NONE ===");
    return;
  }
  Serial.println("=== DUMP_START ===");
  Serial.printf("#run=%lu,uid=%08lX,build=%s,mode=%s,result=%s,t=%.3f,dist=%.0f,"
                "n=%u,lost=%u,vbump=%.2f\n",
                (unsigned long)id, (unsigned long)h.uid, h.build,
                SPEED_PROFILES[h.mode & 3U].name, resultName(h.result),
                h.total_ms * 0.001f, h.dist_mm, (unsigned)h.count, (unsigned)h.lost,
                h.v_bump);
  for (int k = 0; k < 2; ++k) {
    const uint16_t *a = k ? h.adc_max : h.adc_min;
    Serial.printf("#adc_%s=%u;%u;%u;%u;%u;%u;%u;%u\n", k ? "max" : "min", a[0], a[1],
                  a[2], a[3], a[4], a[5], a[6], a[7]);
  }
  Serial.println("t_ms,dist,moc,route,pos,vL,vR,cL,cR,pwmL,pwmR,yaw,tof,eyes,st,act,"
                 "flags,zone,dt_us");
  RunLogSample s;
  uint16_t n = 0;
  while (n < h.count &&
         f.read(reinterpret_cast<uint8_t *>(&s), sizeof(s)) == sizeof(s)) {
    char e[9];
    for (int i = 0; i < 8; ++i)
      e[i] = "0123456789ABCDEF"[(s.eyes >> (4 * i)) & 0x0FU];
    e[8] = '\0';
    Serial.printf("%lu,%u,%u,%u,%d,%d,%d,%d,%d,%d,%d,%.1f,%u,%s,%u,%u,%02X,%02X,%u\n",
                  (unsigned long)s.t2ms * 2UL, (unsigned)s.dist_mm,
                  (unsigned)((s.zone >> 1) & 3U), (unsigned)s.route_mm, (int)s.pos,
                  (int)s.vL, (int)s.vR, (int)s.cL, (int)s.cR, (int)s.pwmL, (int)s.pwmR,
                  s.yaw_ddeg * 0.1f, (unsigned)s.tof_mm, e, (unsigned)(s.st & 0x0FU),
                  (unsigned)(s.st >> 4), (unsigned)s.flags, (unsigned)s.zone,
                  (unsigned)s.dt10us * 20U);
    if ((++n & 15U) == 0U)
      delay(2);
  }
  f.close();
  Serial.printf("=== DUMP_END %u ===\n", (unsigned)n);
}

static void clearRuns() {
  char path[24];
  uint32_t lo = (g_last_run_id >= 2U * RUN_KEEP) ? g_last_run_id - 2U * RUN_KEEP : 1;
  for (uint32_t id = lo; id <= g_last_run_id; ++id) {
    runPath(path, sizeof(path), id);
    if (g_fs_ok && LittleFS.exists(path))
      LittleFS.remove(path);
  }
  Serial.println("[LOG] Da xoa het log");
}

static void captureNvsSnapshot() {
  NVS_ConfigPacket pkt;
  g_storage_nvs.getDefaults(pkt);
  g_sensor_array.getCalibration(pkt.adc_min, pkt.adc_max);
  pkt.kp_base = g_cascade_ctrl.getKpBase();
  pkt.kp_nonlin = g_cascade_ctrl.getKpNonlin();
  pkt.kd_line = g_cascade_ctrl.getKdLine();
  pkt.kp_motor = g_cascade_ctrl.getKpMotor();
  pkt.ki_motor = g_cascade_ctrl.getKiMotor();
  pkt.v_min = g_cascade_ctrl.getVMin();
  pkt.v_max = g_cascade_ctrl.getVMax();
  pkt.k_curve_spd = g_cascade_ctrl.getKCurveSpd();
  portENTER_CRITICAL(&s_ctrl_cmd_mux);
  pkt.speed_mode = static_cast<uint8_t>(g_speed_mode);
  portEXIT_CRITICAL(&s_ctrl_cmd_mux);
  portENTER_CRITICAL(&s_nvs_mux);
  s_nvs_snapshot = pkt;
  portEXIT_CRITICAL(&s_nvs_mux);
}

static void logSpeedModeSerial(SpeedMode mode) {
  uint8_t idx = (static_cast<uint8_t>(mode) <= 3)
                    ? static_cast<uint8_t>(mode)
                    : static_cast<uint8_t>(DEFAULT_SPEED_MODE);
  const SpeedProfile &prof = SPEED_PROFILES[idx];
  Serial.printf(
      "[MODE] Speed=%s (vMin=%.2f, vMax=%.2f, Kp=%.5f, Kd=%.6f, Kcurv=%.5f)\n",
      prof.name, prof.v_min, prof.v_max, prof.kp_base, prof.kd_line,
      prof.k_curve_spd);
}

static void applySpeedMode(SpeedMode mode, bool save_nvs = false,
                           bool log_serial = true) {
  uint8_t idx = (static_cast<uint8_t>(mode) <= 3)
                    ? static_cast<uint8_t>(mode)
                    : static_cast<uint8_t>(DEFAULT_SPEED_MODE);
  SpeedMode safe_mode = static_cast<SpeedMode>(idx);
  portENTER_CRITICAL(&s_ctrl_cmd_mux);
  g_speed_mode = safe_mode;
  portEXIT_CRITICAL(&s_ctrl_cmd_mux);
  const SpeedProfile &prof = SPEED_PROFILES[idx];
  g_cascade_ctrl.setOuterGains(prof.kp_base, DEFAULT_KP_NONLIN, prof.kd_line,
                               DEFAULT_ALPHA_EMA_D);
  g_cascade_ctrl.setSpeedLimits(prof.v_min, prof.v_max);
  g_cascade_ctrl.setKCurveSpd(prof.k_curve_spd);
  g_cascade_ctrl.applyDynamicProfile(prof);
  g_cascade_ctrl.setMaxspeedMode(safe_mode == SpeedMode::MAX);
  if (log_serial) {
    logSpeedModeSerial(safe_mode);
  } else {
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    g_req_log_mode = true;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
  }
  if (save_nvs) {
    captureNvsSnapshot();
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    g_request_nvs_save = true;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
  }
}

static void requestSpeedModeFromUI(SpeedMode mode, bool save_nvs) {
  portENTER_CRITICAL(&s_ctrl_cmd_mux);
  g_pending_speed_mode = mode;
  g_req_save_mode = save_nvs;
  g_req_apply_mode = true;
  portEXIT_CRITICAL(&s_ctrl_cmd_mux);
  g_ui_display.triggerModeBlink(mode);
}

static void processSerialModeCLI() {
  static char cli_buf[32];
  static uint8_t cli_len = 0;
  while (Serial.available() > 0) {
    char ch = static_cast<char>(Serial.read());
    if (ch == '\r' || ch == '\n') {
      if (cli_len == 0)
        continue;
      cli_buf[cli_len] = '\0';
      uint8_t start = 0;
      while (start < cli_len &&
             (cli_buf[start] == ' ' || cli_buf[start] == '\t'))
        start++;
      int end = static_cast<int>(cli_len) - 1;
      while (end >= static_cast<int>(start) &&
             (cli_buf[end] == ' ' || cli_buf[end] == '\t')) {
        cli_buf[end--] = '\0';
      }
      for (uint8_t i = start; cli_buf[i] != '\0'; i++) {
        if (cli_buf[i] >= 'A' && cli_buf[i] <= 'Z')
          cli_buf[i] = static_cast<char>(cli_buf[i] + 32);
      }
      const char *cmd = &cli_buf[start];
      if (strcmp(cmd, "mode1") == 0 || strcmp(cmd, "cham") == 0)
        requestSpeedModeFromUI(SpeedMode::CHAM, true);
      else if (strcmp(cmd, "mode2") == 0 || strcmp(cmd, "vua") == 0)
        requestSpeedModeFromUI(SpeedMode::VUA, true);
      else if (strcmp(cmd, "mode3") == 0 || strcmp(cmd, "nhanh") == 0)
        requestSpeedModeFromUI(SpeedMode::NHANH, true);
      else if (strcmp(cmd, "mode4") == 0 || strcmp(cmd, "max") == 0 ||
               strcmp(cmd, "maxspeed") == 0)
        requestSpeedModeFromUI(SpeedMode::MAX, true);
      else if (strcmp(cmd, "save") == 0) {
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        SpeedMode cur_or_pending =
            g_req_apply_mode ? g_pending_speed_mode : g_speed_mode;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        requestSpeedModeFromUI(cur_or_pending, true);
      } else if (strcmp(cmd, "runs") == 0) {
        listRuns();
      } else if (strcmp(cmd, "logclear") == 0) {
        clearRuns();
      } else if (strncmp(cmd, "dump", 4) == 0) {
        dumpRun((uint32_t)strtoul(cmd + 4, nullptr, 10));
      } else if (strcmp(cmd, "final") == 0) {
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_req_final_test = true;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        Serial.println("[FINAL] Dat xe tren doan thang cuoi, mat doc cach go 1 "
                       "~600 mm, rut USB roi bam START");
      } else if (strncmp(cmd, "bump", 4) == 0) {
        float v = atof(cmd + 4);
        if (v > 0.0f) {
          g_final_run.setVBump(v);
          s_prefs.putFloat("vbump", g_final_run.getVBump());
        }
        Serial.printf("[FINAL] Toc do qua go = %.2f m/s (0.25..0.50, da "
                      "nho)\n",
                      g_final_run.getVBump());
      } else if (strcmp(cmd, "redon") == 0 || strcmp(cmd, "redoff") == 0) {
        g_red_route = (cmd[4] == 'n');
        Serial.printf("[HUST] Duong do: %s\n", g_red_route ? "BAT" : "TAT");
      } else if (strcmp(cmd, "live") == 0) {
        g_live_csv = !g_live_csv;
        Serial.printf("[LIVE_CSV] %s\n", g_live_csv ? "ON" : "OFF");
      } else if (strcmp(cmd, "tof") == 0) {
        g_live_tof = !g_live_tof;
        Serial.printf("[LIVE_TOF] %s\n", g_live_tof ? "ON" : "OFF");
      } else if (strcmp(cmd, "obscompa") == 0) {
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_obs_gate_mode = ObsGateMode::COMPA_ONLY;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        Serial.println("[OBS] Mode=COMPA_ONLY (chi ne vat can o doan Compa)");
      } else if (strcmp(cmd, "obsany") == 0) {
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_obs_gate_mode = ObsGateMode::ANYWHERE;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        Serial.println("[OBS] Mode=ANYWHERE (test ne vat can moi cho)");
      } else if (strcmp(cmd, "obsoff") == 0) {
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_obs_gate_mode = ObsGateMode::OFF;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        Serial.println("[OBS] Mode=OFF (tat tranh vat can)");
      } else if (strcmp(cmd, "mapon") == 0) {
        g_sensor_array.setMapMemoryEnabled(true);
        Serial.println("[MAP] Map Memory = ON (tang toc duong thang + phanh/re som)");
      } else if (strcmp(cmd, "mapoff") == 0) {
        g_sensor_array.setMapMemoryEnabled(false);
        Serial.println("[MAP] Map Memory = OFF (do line thuan tuy)");
      } else if (strcmp(cmd, "status") == 0) {
        RobotTelemetry t_snap = {};
        UIDisplay::fetchTelemetry(t_snap);
        TofSnapshot tof_snap = {};
        g_tof_sensor.getSnapshot(tof_snap);
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        SpeedMode cur_or_pending =
            g_req_apply_mode ? g_pending_speed_mode : g_speed_mode;
        ObsGateMode obs_m = g_obs_gate_mode;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        const SpeedProfile &prof =
            SPEED_PROFILES[static_cast<uint8_t>(cur_or_pending)];
        const char *obs_str =
            (obs_m == ObsGateMode::OFF)
                ? "OFF"
                : ((obs_m == ObsGateMode::ANYWHERE) ? "ANY" : "COMPA");
        Serial.printf(
            "[STATUS] Speed=%s vMin=%.2f vMax=%.2f Kp=%.5f Kd=%.6f "
            "Kcurv=%.5f State=%u Log=%u ToF=%s(%dmm) Obs=%s Map=%s(Z%u)\n",
            prof.name, prof.v_min, prof.v_max, prof.kp_base, prof.kd_line,
            prof.k_curve_spd, (unsigned)t_snap.state, (unsigned)g_log_count,
            tof_snap.ready ? "OK" : "ERR", (int)tof_snap.dist_mm, obs_str,
            g_sensor_array.isMapMemoryEnabled() ? "ON" : "OFF",
            (unsigned)g_sensor_array.getCurrentMapZone());
      }
      cli_len = 0;
    } else if (cli_len < (sizeof(cli_buf) - 1)) {
      cli_buf[cli_len++] = ch;
    }
  }
}

static TaskHandle_t g_handle_control_core1 = NULL;
static TaskHandle_t g_handle_ui_core0 = NULL;

void Task_Realtime_Control_Core1(void *pvParameters) {
  (void)pvParameters;
  TickType_t xLastWakeTime = xTaskGetTickCount();
  uint32_t loop_counter = 0;
  uint32_t prev_us = micros();
  float dt = CONTROL_DT_SEC;
  RobotState last_fsm_state = RobotState::IDLE;
  for (;;) {
    vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    uint32_t now_us = micros();
    uint32_t elapsed_us = now_us - prev_us;
    dt = (elapsed_us > 0U)
             ? constrain((float)elapsed_us * 1e-6f, 0.0005f, 0.010f)
             : CONTROL_DT_SEC;
    prev_us = now_us;
    loop_counter++;
    bool do_stop = false, do_apply_mode = false, do_save_mode = false,
         do_calib = false, do_start = false;
    SpeedMode req_mode = DEFAULT_SPEED_MODE;
    RobotState cur_state_snap;
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    cur_state_snap = g_sys_state;
    if (g_req_stop_run) {
      g_req_stop_run = false;
      do_stop = true;
    } else {
      if (isStoppedState(cur_state_snap) && g_req_apply_mode) {
        g_req_apply_mode = false;
        do_apply_mode = true;
        do_save_mode = g_req_save_mode;
        g_req_save_mode = false;
        req_mode = g_pending_speed_mode;
      }
      if (cur_state_snap == RobotState::IDLE) {
        if (g_req_calib) {
          g_req_calib = false;
          do_calib = true;
        } else if (g_req_start_run) {
          g_req_start_run = false;
          do_start = true;
        }
      }
    }
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);

    if (do_stop) {
      if (cur_state_snap == RobotState::CALIBRATING) {
        g_sensor_array.finalizeCalibration();
      }
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      g_sys_state = RobotState::IDLE;
      if (!isStoppedState(cur_state_snap) &&
          cur_state_snap != RobotState::CALIBRATING && g_log_count > 0) {
        g_request_log_save = true;
        g_log_result = (uint8_t)RobotState::IDLE; // dung bang tay
      }
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      g_motor_encoder.coast();
      g_cascade_ctrl.reset();
      last_fsm_state = RobotState::IDLE;
    } else {
      if (do_apply_mode) {
        applySpeedMode(req_mode, do_save_mode, false);
      }
      if (do_calib) {
        g_sensor_array.beginManualCalibration();
        g_calib_start_ms = millis();
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::CALIBRATING;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      } else if (do_start) {
        g_motor_encoder.resetOdometry();
        g_cascade_ctrl.reset();
        g_sensor_array.resetFSM();
        g_avoid_count = 0;
        g_obs_appr.reset();
        g_final_run.reset();
        g_route_run.reset();
        g_yaw_cal.reset();
        g_cascade_ctrl.setInnerGains(DEFAULT_KP_MOTOR, DEFAULT_KI_MOTOR);
        resetRunLog();
        last_fsm_state = RobotState::IDLE;
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::RUNNING;
        if (g_req_final_test) { // lenh Serial "final"
          g_req_final_test = false;
          g_final_run.forceEnter(FR_ENTER_Y_MM);
          g_cascade_ctrl.setInnerGains(FR_KP_MOTOR, FR_KI_MOTOR);
          g_sys_state = RobotState::FINAL_RUN;
        }
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      }
    }
    float v_meas_L = 0, v_meas_R = 0, ds_step_mm = 0;
    g_motor_encoder.readOdometry(dt, v_meas_L, v_meas_R, ds_step_mm);
    g_log_yaw += (g_motor_encoder.getLastDsL() - g_motor_encoder.getLastDsR()) /
                 YAW_TRACK_MM;
    if (elapsed_us > g_log_dt_max_us)
      g_log_dt_max_us = elapsed_us;

    SensorEstimate sensor_est = {};
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    RobotState current_state = g_sys_state;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    int16_t pwmL = 0, pwmR = 0;
    float v_base_cmd = 0, vL_cmd = 0, vR_cmd = 0;

    switch (current_state) {
    case RobotState::IDLE:
      g_motor_encoder.coast();
      g_cascade_ctrl.reset();
      last_fsm_state = RobotState::IDLE;
      break;
    case RobotState::CALIBRATING: {
      last_fsm_state = RobotState::IDLE;
      uint32_t elapsed = millis() - g_calib_start_ms;
      g_sensor_array.sampleCalibrationStep();
      if (elapsed < 450)
        g_motor_encoder.setOutput(-320, 320, dt);
      else if (elapsed < 1350)
        g_motor_encoder.setOutput(320, -320, dt);
      else if (elapsed < 1800)
        g_motor_encoder.setOutput(-320, 320, dt);
      else if (elapsed < 2400)
        g_motor_encoder.coast();
      else {
        g_motor_encoder.activeBrake();
        g_sensor_array.finalizeCalibration();
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::IDLE;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        captureNvsSnapshot();
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_request_nvs_save = true;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      }
      break;
    }
    case RobotState::RUNNING: {
      g_sensor_array.process(ds_step_mm, g_cascade_ctrl.getKappaFilt(),
                             sensor_est);
      if (sensor_est.state_suggestion == RobotState::FINISH_STOP) {
        pushRunLog(g_motor_encoder.getTotalDistance(),
                   g_sensor_array.getRecentInvExitDist(), sensor_est, v_meas_L,
                   v_meas_R, 0, 0, g_sensor_array.getLogFlags(), true);
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::FINISH_STOP;
        g_request_log_save = true;
        g_log_result = (uint8_t)g_sys_state;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        g_motor_encoder.activeBrake();
        last_fsm_state = RobotState::IDLE;
        break;
      }
      if (sensor_est.state_suggestion == RobotState::EMERGENCY_STOP) {
        pushRunLog(g_motor_encoder.getTotalDistance(),
                   g_sensor_array.getRecentInvExitDist(), sensor_est, v_meas_L,
                   v_meas_R, 0, 0, g_sensor_array.getLogFlags(), true);
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::EMERGENCY_STOP;
        g_request_log_save = true;
        g_log_result = (uint8_t)g_sys_state;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        g_motor_encoder.activeBrake();
        last_fsm_state = RobotState::IDLE;
        break;
      }
      g_yaw_cal.track(g_motor_encoder.getLastDsL(), g_motor_encoder.getLastDsR(),
                      sensor_est.line_error,
                      sensor_est.state_suggestion == RobotState::RUNNING,
                      g_sensor_array.passedInvZone(),
                      g_sensor_array.getRecentInvExitDist(),
                      g_sensor_array.getTrackedDist());
      bool final_reached = g_final_run.track(
          g_motor_encoder.getLastDsL(), g_motor_encoder.getLastDsR(),
          sensor_est.line_error, sensor_est.active_count,
          sensor_est.state_suggestion == RobotState::RUNNING,
          g_sensor_array.passedGapAfterInv(), g_sensor_array.getRecentGapDist(),
          g_sensor_array.passedInvZone(), g_sensor_array.getRecentInvExitDist(),
          g_sensor_array.getTrackedDist());
      // [V6-1] Thanh tren chu HUST: dem nhanh chu T, ham va vao quy dao duong do o tuong U|S
      float top_cap = 9.0f;
      bool route_go =
          g_red_route &&
          g_route_run.watchTopBar(
              g_final_run.isAnchored() && g_sensor_array.onTopBar(),
              g_sensor_array.getRecentGapDist(), g_final_run.getThetaDeg(),
              0.5f * (v_meas_L + v_meas_R), sensor_est.norm_filtered,
              sensor_est.line_pos, top_cap);
      g_sensor_array.setTopBarCap(top_cap);
      g_sensor_array.setForceLeft(
          g_final_run.forceLeft() ||
          (g_final_run.isAnchored() && g_final_run.getY() < 60.0f &&
           g_sensor_array.getRecentGapDist() > 4250.0f));
      if (route_go || final_reached) {
        RobotState ns = route_go ? RobotState::ROUTE_RUN : RobotState::FINAL_RUN;
        if (!route_go)
          g_final_run.seed(0.5f * (v_meas_L + v_meas_R), sensor_est.line_pos);
        g_cascade_ctrl.setInnerGains(FR_KP_MOTOR, FR_KI_MOTOR);
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = ns;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        last_fsm_state = ns;
      }
      bool split_resync = g_sensor_array.consumeSplitCrossResync();
      if (sensor_est.state_suggestion != last_fsm_state || split_resync) {
        if (last_fsm_state == RobotState::LINE_LOST &&
            sensor_est.state_suggestion == RobotState::RUNNING) {
          g_cascade_ctrl.dampIntegrals(0.25f);
        }
        g_cascade_ctrl.resyncLinePosition(sensor_est.line_pos);
        last_fsm_state = sensor_est.state_suggestion;
      }

      // Kiem tra cam bien khoang cach VL53L0X (du lieu cap nhat tu Core 0, khong chan 1000Hz)
      TofSnapshot tof_snap = {};
      g_tof_sensor.getSnapshot(tof_snap);
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      ObsGateMode obs_mode = g_obs_gate_mode;
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      bool tof_fresh = tof_snap.ready && tof_snap.in_range &&
                       ((millis() - tof_snap.last_update_ms) <=
                        TOF_STALE_TIMEOUT_MS);
      bool obs_zone_ok = (obs_mode == ObsGateMode::ANYWHERE) ||
                         (obs_mode == ObsGateMode::COMPA_ONLY &&
                          g_sensor_array.isInCompaObstacleZone());
      bool obs_armed =
          (obs_mode != ObsGateMode::OFF) && obs_zone_ok && (g_avoid_count < OBSTACLE_MAX_COUNT) &&
          !(g_sensor_array.passedCompaObs() &&
            g_sensor_array.getRecentGapDist() > 1650.0f);
      bool obs_slow_active =
          obs_armed && tof_fresh && (tof_snap.dist_mm <= tof_snap.trig_mm + 8);

      bool obs_trig = false;
      if (!obs_armed || !tof_fresh)
        g_obs_appr.reset();
      else
        obs_trig = g_obs_appr.feed(tof_snap.last_update_ms,
                                   g_sensor_array.getRecentGapDist(),
                                   (float)tof_snap.dist_mm, sensor_est.line_error);
      bool obs_blind = obs_armed && !g_sensor_array.passedCompaObs() && g_sensor_array.passedGapAfterInv() &&
                       tof_snap.ready &&
                       g_sensor_array.getRecentGapDist() > CB_BLIND_GAP_MM &&
                       g_sensor_array.getRecentGapDist() < CB_BLIND_GAP_MM + 80.0f;
      if (((obs_armed && tof_fresh && obs_trig) || obs_blind) &&
          (sensor_est.state_suggestion == RobotState::RUNNING)) {
        g_avoid_count++;
        g_avoid_trig_mm = tof_snap.trig_mm;
        g_avoid_min_tof = tof_snap.dist_mm;
        g_bypass.begin(g_sensor_array.getRecentGapDist(), sensor_est.line_pos,
                       (float)tof_snap.dist_mm, 0.5f * (v_meas_L + v_meas_R));
        if (!(tof_fresh && obs_trig))
          g_bypass.beginBlindArc(g_sensor_array.getRecentGapDist(),
                                 sensor_est.line_pos,
                                 0.5f * (v_meas_L + v_meas_R));
        g_cascade_ctrl.dampIntegrals(0.0f);
        sensor_est.state_suggestion = RobotState::OBSTACLE_AVOID;
        pushRunLog(g_motor_encoder.getTotalDistance(),
                   g_sensor_array.getRecentInvExitDist(), sensor_est, v_meas_L,
                   v_meas_R, 0, 0, g_sensor_array.getLogFlags(), true);
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::OBSTACLE_AVOID;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        last_fsm_state = RobotState::OBSTACLE_AVOID;
        break;
      }

      ControlInput ctrl_in = {};
      ctrl_in.line_error = sensor_est.line_error;
      ctrl_in.line_pos = sensor_est.line_pos;
      ctrl_in.v_meas_L = v_meas_L;
      ctrl_in.v_meas_R = v_meas_R;
      ctrl_in.ds_L = g_motor_encoder.getLastDsL();
      ctrl_in.ds_R = g_motor_encoder.getLastDsR();
      ctrl_in.ds_step_mm = ds_step_mm;
      ctrl_in.bat_voltage = g_ui_display.getBatteryVoltage();
      ctrl_in.dt = dt;
      ctrl_in.fsm_state = sensor_est.state_suggestion;
      ctrl_in.inverted_mode = sensor_est.inverted_mode;
      ctrl_in.obstacle_slow_active = obs_slow_active;
      ctrl_in.curr_pwm_L = g_motor_encoder.getCurrPwmL();
      ctrl_in.curr_pwm_R = g_motor_encoder.getCurrPwmR();
      g_sensor_array.fillControlContext(ctrl_in.ctx);
      ControlOutput ctrl_out = {};
      g_cascade_ctrl.update(ctrl_in, ctrl_out);
      pwmL = ctrl_out.pwm_L;
      pwmR = ctrl_out.pwm_R;
      v_base_cmd = ctrl_out.v_base_cmd;
      vL_cmd = ctrl_out.v_L_cmd;
      vR_cmd = ctrl_out.v_R_cmd;
      if (ctrl_out.release_corner_brake) {
        g_sensor_array.releaseCornerBrake();
      }
      g_motor_encoder.setOutput(pwmL, pwmR, dt, ctrl_out.eff_slew_rate);
      g_log_cL = vL_cmd;
      g_log_cR = vR_cmd;
      pushRunLog(g_motor_encoder.getTotalDistance(),
                 g_sensor_array.getRecentInvExitDist(), sensor_est, v_meas_L,
                 v_meas_R, pwmL, pwmR, g_sensor_array.getLogFlags());
      break;
    }
    case RobotState::OBSTACLE_AVOID: {
      uint8_t ir_active = 0;
      float ir_pos = 0.0f;
      bool ir_center = false;
      bool line_seen = g_sensor_array.readLineDetectedRaw(
          ir_active, ir_pos, ir_center, sensor_est.norm_filtered);
      sensor_est.active_count = ir_active;
      sensor_est.line_pos = ir_pos;
      sensor_est.line_error = ir_pos;
      sensor_est.state_suggestion = RobotState::OBSTACLE_AVOID;

      float eff_slew = 16000.0f;
      TofSnapshot av_tof = {};
      g_tof_sensor.getSnapshot(av_tof);
      if (av_tof.in_range && av_tof.dist_mm < g_avoid_min_tof)
        g_avoid_min_tof = av_tof.dist_mm;
      float ds_along = 0.0f;
      CompaBypass::Result res = g_bypass.update(
          g_motor_encoder.getLastDsL(), g_motor_encoder.getLastDsR(), dt,
          sensor_est.norm_filtered, vL_cmd, vR_cmd, ds_along);
      eff_slew = 22000.0f;
      v_base_cmd = 0.5f * (vL_cmd + vR_cmd);
      g_sensor_array.advanceOdometryOnly(ds_along);
      if (res == CompaBypass::Result::DONE) {
        float rejoin_pos = line_seen ? ir_pos : g_bypass.getLastPos();
        g_sensor_array.onObstacleAvoidComplete(
            rejoin_pos, g_bypass.isBlind() || g_avoid_min_tof <= 162 ||
                            false);
        g_sensor_array.setGapDist(g_bypass.getGap());
        g_cascade_ctrl.resyncLinePosition(rejoin_pos);
        g_cascade_ctrl.dampIntegrals(0.25f);
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::RUNNING;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        last_fsm_state = RobotState::RUNNING;
      }
      g_cascade_ctrl.updateVelocityDirect(
          vL_cmd, vR_cmd, v_meas_L, v_meas_R, g_motor_encoder.getCurrPwmL(),
          g_motor_encoder.getCurrPwmR(), g_ui_display.getBatteryVoltage(), dt,
          eff_slew, pwmL, pwmR);
      g_motor_encoder.setOutput(pwmL, pwmR, dt, eff_slew);
      g_log_cL = vL_cmd;
      g_log_cR = vR_cmd;
      pushRunLog(g_motor_encoder.getTotalDistance(),
                 g_sensor_array.getRecentInvExitDist(), sensor_est, v_meas_L,
                 v_meas_R, pwmL, pwmR, g_sensor_array.getLogFlags());
      break;
    }
    case RobotState::ROUTE_RUN: {
      uint8_t ir_active = 0;
      float ir_pos = 0.0f;
      bool ir_center = false;
      bool seen = g_sensor_array.readLineDetectedRaw(ir_active, ir_pos, ir_center,
                                                     sensor_est.norm_filtered);
      RouteRun::Result rr = g_route_run.update(
          g_motor_encoder.getLastDsL(), g_motor_encoder.getLastDsR(), dt,
          sensor_est.norm_filtered, vL_cmd, vR_cmd);
      sensor_est.active_count = ir_active;
      sensor_est.line_pos = g_route_run.getLatErr() * (-1000.0f / SENSOR_PITCH_MM);
      sensor_est.line_error = sensor_est.line_pos;
      sensor_est.state_suggestion = RobotState::ROUTE_RUN;
      v_base_cmd = 0.5f * (vL_cmd + vR_cmd);
      g_sensor_array.advanceOdometryOnly(ds_step_mm);
      if (rr == RouteRun::Result::TO_FINAL) {
        g_final_run.forceEnter(g_route_run.getY());
        g_final_run.seedFull(v_base_cmd, g_route_run.getLatErr(),
                             g_route_run.getHdgErr());
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::FINAL_RUN;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      } else if (rr == RouteRun::Result::LOST) { // tra ve do line thuong
        g_final_run.setPose(g_route_run.getY(), g_route_run.getTheta());
        g_sensor_array.onObstacleAvoidComplete(seen ? ir_pos : 0.0f);
        g_cascade_ctrl.setInnerGains(DEFAULT_KP_MOTOR, DEFAULT_KI_MOTOR);
        g_cascade_ctrl.resyncLinePosition(seen ? ir_pos : 0.0f);
        g_cascade_ctrl.dampIntegrals(0.25f);
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = RobotState::RUNNING;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        last_fsm_state = RobotState::RUNNING;
      }
      constexpr float RR_SLEW = 22000.0f;
      g_cascade_ctrl.updateVelocityDirect(
          vL_cmd, vR_cmd, v_meas_L, v_meas_R, g_motor_encoder.getCurrPwmL(),
          g_motor_encoder.getCurrPwmR(), g_ui_display.getBatteryVoltage(), dt,
          RR_SLEW, pwmL, pwmR);
      g_motor_encoder.setOutput(pwmL, pwmR, dt, RR_SLEW);
      g_log_cL = vL_cmd;
      g_log_cR = vR_cmd;
      pushRunLog(g_motor_encoder.getTotalDistance(), g_route_run.getProgress(),
                 sensor_est, v_meas_L, v_meas_R, pwmL, pwmR,
                 g_sensor_array.getLogFlags());
      break;
    }
    case RobotState::FINAL_RUN: {
      uint8_t ir_active = 0;
      float ir_pos = 0.0f;
      bool ir_center = false;
      g_sensor_array.readLineDetectedRaw(ir_active, ir_pos, ir_center,
                                         sensor_est.norm_filtered);
      FinalRun::Result res = g_final_run.update(
          g_motor_encoder.getLastDsL(), g_motor_encoder.getLastDsR(), v_meas_L,
          v_meas_R, dt, sensor_est.norm_filtered, vL_cmd, vR_cmd);
      sensor_est.active_count = ir_active;
      sensor_est.line_pos = -g_final_run.getLatErr() * (1000.0f / SENSOR_PITCH_MM);
      sensor_est.line_error = sensor_est.line_pos;
      sensor_est.state_suggestion = RobotState::FINAL_RUN;
      v_base_cmd = 0.5f * (vL_cmd + vR_cmd);
      if (res != FinalRun::Result::IN_PROGRESS) {
        RobotState end_st = (res == FinalRun::Result::DONE)
                                ? RobotState::FINISH_STOP
                                : RobotState::EMERGENCY_STOP;
        sensor_est.state_suggestion = end_st;
        pushRunLog(g_motor_encoder.getTotalDistance(), g_final_run.getY(),
                   sensor_est, v_meas_L, v_meas_R, 0, 0,
                   g_sensor_array.getLogFlags(), true);
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_sys_state = end_st;
        g_request_log_save = true;
        g_log_result = (uint8_t)g_sys_state;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
        g_motor_encoder.activeBrake();
        g_cascade_ctrl.setInnerGains(DEFAULT_KP_MOTOR, DEFAULT_KI_MOTOR);
        last_fsm_state = RobotState::IDLE;
        break;
      }
      constexpr float FR_SLEW = 16000.0f;
      g_cascade_ctrl.updateVelocityDirect(
          vL_cmd, vR_cmd, v_meas_L, v_meas_R, g_motor_encoder.getCurrPwmL(),
          g_motor_encoder.getCurrPwmR(), g_ui_display.getBatteryVoltage(), dt,
          FR_SLEW, pwmL, pwmR);
      g_motor_encoder.setOutput(pwmL, pwmR, dt, FR_SLEW);
      g_log_cL = vL_cmd;
      g_log_cR = vR_cmd;
      // Trong doan nay cot invDist cua log = toa do Y (mm) tren doan cuoi
      pushRunLog(g_motor_encoder.getTotalDistance(), g_final_run.getY(),
                 sensor_est, v_meas_L, v_meas_R, pwmL, pwmR,
                 g_sensor_array.getLogFlags());
      break;
    }
    case RobotState::FINISH_STOP:
    case RobotState::EMERGENCY_STOP:
    default:
      g_motor_encoder.activeBrake();
      last_fsm_state = RobotState::IDLE;
      break;
    }

    RobotTelemetry telem = {};
    telem.line_pos = sensor_est.line_pos;
    telem.line_error = sensor_est.line_error;
    telem.v_base_cmd = v_base_cmd;
    telem.v_L_cmd = vL_cmd;
    telem.v_R_cmd = vR_cmd;
    telem.v_L_meas = v_meas_L;
    telem.v_R_meas = v_meas_R;
    telem.total_dist_mm = g_motor_encoder.getTotalDistance();
    telem.bat_voltage = g_ui_display.getBatteryVoltage();
    telem.pwm_L = pwmL;
    telem.pwm_R = pwmR;
    for (int i = 0; i < 8; ++i)
      telem.sensor_norm[i] = sensor_est.norm_filtered[i];
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    telem.state = g_sys_state;
    telem.speed_mode = g_speed_mode;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    TofSnapshot tof_t = {};
    g_tof_sensor.getSnapshot(tof_t);
    telem.tof_dist_mm = tof_t.dist_mm;
    telem.tof_ok = tof_t.ready;
    telem.loop_count = loop_counter;
    UIDisplay::publishTelemetry(telem);
  }
}

void Task_UI_And_Telemetry_Core0(void *pvParameters) {
  (void)pvParameters;
  const TickType_t xFrequency = pdMS_TO_TICKS(UI_DT_MS);
  bool arm_start_pending = false;
  uint32_t arm_start_until_ms = 0;
  uint32_t last_csv_ms = 0;
  uint32_t last_tof_print_ms = 0;
  for (;;) {
    vTaskDelay(xFrequency);
    g_tof_sensor.poll();
    g_ui_display.updateBatteryVoltage();
    TofSnapshot tof_ui = {};
    g_tof_sensor.getSnapshot(tof_ui);
    uint32_t now_ui = millis();
    bool tof_near = tof_ui.ready && tof_ui.in_range &&
                    ((now_ui - tof_ui.last_update_ms) <= TOF_STALE_TIMEOUT_MS) &&
                    (tof_ui.dist_mm <= tof_ui.trig_mm);
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    RobotState ui_sys_state = g_sys_state;
    SpeedMode ui_speed_mode = g_speed_mode;
    bool ui_log_mode = g_req_log_mode;
    if (ui_log_mode)
      g_req_log_mode = false;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    if (ui_log_mode) {
      logSpeedModeSerial(ui_speed_mode);
    }
    bool is_idle = (ui_sys_state == RobotState::IDLE);
    bool is_stopped = isStoppedState(ui_sys_state);
    g_ui_display.scanButtons(is_idle, is_stopped);
    g_ui_display.updateStatusLed(ui_sys_state, ui_speed_mode, arm_start_pending,
                                 tof_near);

    if (g_ui_display.wasStartPressed()) {
      if (is_idle) {
        arm_start_pending = !arm_start_pending;
        arm_start_until_ms = millis() + 250UL;
      } else {
        arm_start_pending = false;
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_req_stop_run = true;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      }
    }
    if (g_ui_display.wasCalibPressed() && is_idle) {
      arm_start_pending = false;
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      g_req_calib = true;
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    }
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    bool mode_guard_ok = is_stopped && !arm_start_pending && !g_req_start_run &&
                         !g_req_calib;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    if (g_ui_display.wasModePressed() && mode_guard_ok) {
      uint8_t next_idx = (static_cast<uint8_t>(ui_speed_mode) + 1) % 4;
      requestSpeedModeFromUI(static_cast<SpeedMode>(next_idx), true);
    }
    if (arm_start_pending) {
      portENTER_CRITICAL(&s_ctrl_cmd_mux);
      bool cancel_arm = (!is_idle || g_req_calib);
      portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      if (cancel_arm) {
        arm_start_pending = false;
      } else if ((int32_t)(millis() - arm_start_until_ms) >= 0) {
        arm_start_pending = false;
        portENTER_CRITICAL(&s_ctrl_cmd_mux);
        g_req_start_run = true;
        portEXIT_CRITICAL(&s_ctrl_cmd_mux);
      }
    }
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    bool allow_cli = is_stopped && !arm_start_pending && !g_req_start_run &&
                     !g_req_calib;
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    if (allow_cli) {
      processSerialModeCLI();
    }
    bool do_nvs_save = false;
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    if (g_request_nvs_save && is_stopped && !arm_start_pending &&
        !g_req_start_run) {
      g_request_nvs_save = false;
      do_nvs_save = true;
    }
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    if (do_nvs_save) {
      NVS_ConfigPacket pkt;
      portENTER_CRITICAL(&s_nvs_mux);
      pkt = s_nvs_snapshot;
      portEXIT_CRITICAL(&s_nvs_mux);
      g_storage_nvs.save(pkt);
    }
    bool do_log_save = false;
    portENTER_CRITICAL(&s_ctrl_cmd_mux);
    if (g_request_log_save && is_stopped && !arm_start_pending &&
        !g_req_start_run) {
      g_request_log_save = false;
      do_log_save = true;
    }
    portEXIT_CRITICAL(&s_ctrl_cmd_mux);
    if (do_log_save) {
      saveRunLogToFlash(static_cast<RobotState>(g_log_result));
    }
    RobotTelemetry telem;
    UIDisplay::fetchTelemetry(telem);
    if (g_live_csv && (now_ui - last_csv_ms >= 50UL)) {
      last_csv_ms = now_ui;
      g_ui_display.streamTelemetryCSV(telem);
    }
    if (g_live_tof && is_stopped && (now_ui - last_tof_print_ms >= 100UL)) {
      last_tof_print_ms = now_ui;
      if (!tof_ui.ready) {
        Serial.println("[TOF] Khong san sang!");
      } else if (tof_ui.in_range) {
        Serial.printf("Raw: %4u mm | Thuc (bu %d): %4d mm %s\n",
                      (unsigned)tof_ui.raw_mm, TOF_OFFSET_MM,
                      (int)tof_ui.dist_mm,
                      (tof_ui.dist_mm <= tof_ui.trig_mm)
                          ? "<-- VAT CAN!"
                          : "");
      } else {
        Serial.printf("Raw: %4u mm | Ngoai tam do\n", (unsigned)tof_ui.raw_mm);
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(100);
  WiFi.mode(WIFI_OFF);
  btStop();
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  Serial.printf("[BOOT] Geom W=%.3f L=%.1f PCB=%.0fx%.0fmm Wing=%.0fx%.0fmm "
                "Holes=%.0fmm Pitch=%.1fmm Vbat=%.1fV\n",
                WHEEL_TRACK_MM, SENSOR_BAR_LENGTH_MM, PCB_WIDTH_MM,
                PCB_LENGTH_MM, ARC_WIDTH_MM, ARC_CURVATURE_MM,
                MOUNT_HOLE_PITCH_MM, SENSOR_PITCH_MM, V_BAT_NOMINAL);

  g_motor_encoder.init();
  g_sensor_array.init();
  g_cascade_ctrl.init();
  g_storage_nvs.init();
  g_ui_display.init();
  g_tof_sensor.init();
  g_fs_ok = LittleFS.begin(true);
  initRunLog();
  g_final_run.setVBump(s_prefs.getFloat("vbump", FR_V_BUMP_DEFAULT));

  NVS_ConfigPacket cfg;
  bool nvs_loaded = g_storage_nvs.load(cfg);
  bool calib_valid = true;
  if (nvs_loaded) {
    for (int i = 0; i < 8; i++) {
      if (cfg.adc_min[i] >= cfg.adc_max[i] || cfg.adc_max[i] > 4095) {
        calib_valid = false;
        break;
      }
    }
  }
  bool nvs_valid = nvs_loaded && calib_valid && isfinite(cfg.kp_base) &&
                   cfg.kp_base > 0.0f && isfinite(cfg.kp_nonlin) &&
                   cfg.kp_nonlin >= 0.0f && isfinite(cfg.kd_line) &&
                   cfg.kd_line >= 0.0f && isfinite(cfg.kp_motor) &&
                   cfg.kp_motor >= 0.0f && isfinite(cfg.ki_motor) &&
                   cfg.ki_motor >= 0.0f && isfinite(cfg.v_min) &&
                   isfinite(cfg.v_max) && isfinite(cfg.k_curve_spd) &&
                   cfg.k_curve_spd >= 0.0f && cfg.v_min >= 0.1f &&
                   cfg.v_max >= cfg.v_min && cfg.v_max <= V_WHEEL_SAT_MPS &&
                   cfg.speed_mode <= 3;
  if (nvs_valid) {
    g_sensor_array.setCalibration(cfg.adc_min, cfg.adc_max);
    // Luon ap dung bo KP/KD/v_min/v_max & KP/KI dong co moi trong code (da giam rung)
    // nhung GIU NGUYEN Calib IR va SpeedMode da luu trong NVS!
    g_cascade_ctrl.setInnerGains(DEFAULT_KP_MOTOR, DEFAULT_KI_MOTOR);
    SpeedMode saved_mode = (cfg.speed_mode <= 3)
                               ? static_cast<SpeedMode>(cfg.speed_mode)
                               : DEFAULT_SPEED_MODE;
    applySpeedMode(saved_mode, false, true);
  } else {
    g_cascade_ctrl.setInnerGains(DEFAULT_KP_MOTOR, DEFAULT_KI_MOTOR);
    applySpeedMode(DEFAULT_SPEED_MODE, false, true);
  }

  xTaskCreatePinnedToCore(Task_Realtime_Control_Core1, "Control_Core1", 6144,
                          NULL, 5, &g_handle_control_core1, 1);
  xTaskCreatePinnedToCore(Task_UI_And_Telemetry_Core0, "UI_Core0", 6144, NULL,
                          1, &g_handle_ui_core0, 0);
}

void loop() { vTaskDelete(NULL); }
