# Phần cứng

## Linh kiện

| SL | Linh kiện | Ghi chú |
| :---: | --- | --- |
| 1 | ESP32 DevKit 30 chân, USB-C | |
| 1 | Thanh cảm biến line 8 mắt analog, dạng cánh cong 100 × 70 mm | Cấp 5 V. Nền trắng cho ADC cao, vạch đen cho ADC thấp |
| 1 | Module TB6612FNG | Chân STBY nối thẳng 3,3 V |
| 2 | Động cơ JGA25-370, 620 RPM, có encoder | |
| 2 | Bánh cao su Ø68 mm, rộng 27 mm, khớp trục 4 mm | |
| 1 | Cảm biến khoảng cách VL53L0X (CJVL53L0X V2) | Gắn ở mép trước bo mạch |
| 1 | Module hạ áp LM2596 | Chỉnh đúng 5,0 V **trước khi** nối vào ESP32 |
| 1 | Pin LiPo 3S 11,1 V, giắc T-Plug | |
| 1 | Tụ 470 µF / 16 V | Gắn sát VM–GND của TB6612FNG |
| 2 | Nút nhấn | START và MODE |
| 1 | Công tắc nguồn | |
| 1 | Bi đỡ gắn dưới thân xe | |
| 1 bộ | Vỏ in 3D: thân và nắp | Xem phần [Vỏ xe](#vỏ-xe-in-3d) |

## Sơ đồ dây

![Sơ đồ đấu dây ESP32](../docs/assets/so_do_day.svg)

| Nhóm | Chân ESP32 | Nối tới |
| --- | --- | --- |
| 8 mắt cảm biến | 36, 39, 34, 35, 32, 33, 25, 26 | S0 → S7, từ trái sang phải |
| TB6612 kênh A | 18, 21, 14 | AIN1, AIN2, PWMA → **motor phải** |
| TB6612 kênh B | 22, 19, 27 | BIN1, BIN2, PWMB → **motor trái** |
| Encoder | 4, 5 | Pha A, B **bánh phải** |
| Encoder | 16, 17 | Pha A, B **bánh trái** |
| VL53L0X | 23, 15 | SDA, SCL |
| Nút | 13, 12 | START, MODE, nút còn lại nối GND |
| LED | 2 | LED trên bo ESP32 |

Lưu ý khi đấu dây:

- **Motor và encoder trên xe đang cắm chéo trái/phải.** Code bù bằng `SWAP_LR_MOTOR_AND_ENC = 1`, đồng thời đảo chiều quay. Nếu cắm lại đúng cổng thì đổi thành 0, nếu không xe sẽ lái ngược.
- **Không giữ nút MODE (GPIO12) khi bật nguồn**, ESP32 có thể không khởi động.
- **Không nối mạch đo áp pin vào GPIO27**, chân này đang xuất PWMB.
- **Không dùng GPIO23 làm STBY**, chân này là SDA của VL53L0X.
- Tắt pin 3S trước khi cắm USB để nạp code hoặc lấy log.

Sau khi đấu xong, nên kê bánh lên khỏi mặt bàn rồi chạy thử để kiểm tra chiều quay.

## Kích thước cảm biến

![Hình học thanh cảm biến](../docs/assets/cam_bien_canh_cong.svg)

Khoảng cách 100,5 mm từ trục bánh tới hàng 6 mắt trước là giá trị đang dùng trong code. Nếu thay vị trí gá, đo lại và sửa `SENSOR_BAR_LENGTH_MM`.

## Vỏ xe in 3D

Phiên bản **v2 OptB**, vẽ bằng SolidWorks 2026. Pin đặt ngang và dời lên phía trước để giảm bốc đầu khi tăng tốc.

![Vỏ xe ghép và tách lớp](../docs/assets/vo_xe_ghep.png)

| Chi tiết | Kích thước (mm) | File |
| --- | --- | --- |
| Nắp | 96 × 120 × 24 | [SLDPRT](cad/NapXe_v2_OptB_Khit_SW2026.SLDPRT) · [STEP](cad/NapXe_v2_OptB_Khit_SW2026.STEP) · [STL](cad/NapXe_v2_OptB_Khit_SW2026.STL) |
| Thân | 126 × 120 × 32,67 | Chưa có trong repo (`ThanXe_v2_OptB_SW2026.SLDPRT`) |
| Lắp ghép | | [SLDASM](cad/LapGhep_v2_OptB_Khit_SW2026.SLDASM), cần cả file nắp và file thân đặt cùng thư mục |

| Thân | Nắp |
| --- | --- |
| ![Thân xe](../docs/assets/vo_xe_than.png) | ![Nắp xe](../docs/assets/vo_xe_nap.png) |
