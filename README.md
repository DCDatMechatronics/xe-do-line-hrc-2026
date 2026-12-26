# Xe dò line HRC 2026

Firmware, phần cứng, bản vẽ vỏ và tài liệu của xe dò line thi **HUST Robotics Competition 2026**, bảng sinh viên. Xe dùng ESP32, 8 mắt cảm biến analog, 2 động cơ có encoder và cảm biến khoảng cách VL53L0X để né vật cản.

<p align="center">
  <img src="docs/assets/xe.jpg" alt="Xe dò line" width="34%">
  <img src="docs/assets/xe_truoc.jpg" alt="Xe nhìn từ phía trước" width="26%">
  <img src="docs/assets/xe_sau.jpg" alt="Xe nhìn từ phía sau" width="32%">
</p>

## Thông số chính

| Hạng mục | Thông số |
| --- | --- |
| Vi điều khiển | ESP32 DevKit 30 chân, USB-C |
| Cảm biến line | 8 mắt analog cánh cong (6 mắt hàng trước, 2 mắt cánh lùi 18 mm) |
| Động cơ | 2 × JGA25-370 620 RPM, encoder 408,3 xung/vòng (đếm 4x) |
| Driver | TB6612FNG, PWM 5 kHz, 10 bit |
| Cảm biến vật cản | VL53L0X, I2C |
| Bánh xe | Ø68 mm, rộng 27 mm, tâm hai bánh cách nhau 155,3 mm |
| Nguồn | LiPo 3S 11,1 V, hạ áp 5 V bằng LM2596 |
| Vòng điều khiển | 1000 Hz trên Core 1; đọc nút, ToF và Serial 50 Hz trên Core 0 |

## Cấu trúc repo

| Thư mục | Nội dung |
| --- | --- |
| [`firmware/`](firmware/README.md) | Code chung kết v6.4, code vòng loại 19/12, cách nạp, lệnh Serial, định dạng log |
| [`hardware/`](hardware/README.md) | Linh kiện, sơ đồ dây, bảng chân, bản vẽ vỏ in 3D |
| [`docs/NGUYEN_LY.md`](docs/NGUYEN_LY.md) | Xe bám line, chọn tốc độ và qua từng thử thách như thế nào |
| [`docs/SA_BAN.md`](docs/SA_BAN.md) | Sa bàn vòng loại, chung kết và các điểm chính trong thể lệ |
| [`docs/nghien_cuu/`](docs/nghien_cuu/BANH_XE_VA_DO_BAM.md) | Nghiên cứu bánh xe và độ bám |
| [`tools/lay_log/`](tools/lay_log) | Script Windows lấy log lượt chạy qua USB |
| [`CHANGELOG.md`](CHANGELOG.md) | Các thay đổi của firmware chung kết |

## Bắt đầu nhanh

1. Cài Arduino IDE, gói board **esp32 của Espressif** (đã biên dịch với bản 2.0.17) và thư viện **Adafruit VL53L0X**.
2. Mở [`Code_Do_ChungKet_v6_4.ino`](firmware/Code_Do_ChungKet_v6_4/Code_Do_ChungKet_v6_4.ino), chọn board **ESP32 Dev Module**, chọn cổng COM rồi nạp.
3. Đặt cảm biến vắt ngang vạch đen, **giữ nút START khoảng 1 giây**. Xe tự lắc trái phải 2,4 giây để lấy ngưỡng đen trắng rồi lưu lại.
4. Bấm **MODE** để chọn cấp tốc độ, LED nháy 1 đến 4 lần. Nên chạy cấp 1 trước.
5. Đặt xe vào ô Start, **bấm ngắn START** để chạy. Bấm lần nữa để dừng.
6. Chạy xong, chờ LED nháy nhanh rồi **sáng liền 1 giây** mới tắt pin. Lúc đó log đã lưu xong.

> **Không giữ nút MODE khi bật nguồn.** Nút này nối GPIO12, là chân chọn chế độ khởi động; giữ nút lúc cấp điện có thể làm ESP32 không khởi động.

## Bốn cấp tốc độ (v6.4)

| LED | Cấp | Dải tốc độ | Trần khi vào cua |
| :---: | --- | --- | --- |
| 1 nháy | CHAM (mặc định) | 0,34 – 0,85 m/s | 0,48 m/s |
| 2 nháy | VUA | 0,36 – 1,00 m/s | 0,48 m/s |
| 3 nháy | NHANH | 0,38 – 1,25 m/s | 0,54 m/s |
| 4 nháy | MAX | 0,44 – 1,38 m/s | 0,60 m/s |

## Tình trạng

- `vong_loai_19_12_finalok` là bản chốt cho vòng loại ngày 19/12/2026.
- `Code_Do_ChungKet_v6_4` là bản mới nhất cho chung kết. Dòng v6 đã chạy thử trên xe và được sửa theo log ngày 25/12/2026. Repo chưa có log lượt chạy nào của riêng v6.4, nên hãy chạy thử ở cấp CHAM trước khi tăng tốc.

## Nguồn tham khảo

- [dochitran/xe-do-line-hust-2026](https://github.com/dochitran/xe-do-line-hust-2026): repo của thành viên trong nhóm. Ảnh xe, ảnh render vỏ, sơ đồ gốc và bài nghiên cứu bánh xe lấy từ đây; hai sơ đồ đã sửa lại cho khớp cách đấu dây và kích thước dùng trong code của repo này.
- Sơ đồ chân và firmware vòng loại kế thừa cấu hình phần cứng "HaiBui", ghi trong phần đầu mỗi file `.ino`.
- Bản vẽ sa bàn và thể lệ trong [`docs/ban_to_chuc/`](docs/ban_to_chuc) thuộc Ban Tổ chức HRC 2026.
