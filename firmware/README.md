# Firmware

| Thư mục | Dùng cho | Khác biệt chính |
| --- | --- | --- |
| [`Code_Do_ChungKet_v6_4`](Code_Do_ChungKet_v6_4/Code_Do_ChungKet_v6_4.ino) | Sa bàn chung kết | Nhớ bản đồ theo mốc, đi chữ HUST theo quỹ đạo tính sẵn, né trụ Ø30, điều khiển riêng đoạn gờ giảm tốc và về đích, lưu log 5 lượt |
| [`vong_loai_19_12_finalok`](vong_loai_19_12_finalok/vong_loai_19_12_finalok.ino) | Sa bàn vòng loại 19/12 | Dò line toàn sân, né vật cản bằng ToF ở đoạn compa, lưu log 1 lượt |

Arduino IDE yêu cầu tên thư mục trùng tên file `.ino`, nên đừng đổi tên riêng một trong hai.

## Cài đặt và nạp

1. Arduino IDE > Boards Manager > cài **esp32 by Espressif Systems**. Cả hai file đã biên dịch thành công với bản **2.0.17**.
2. Library Manager > cài **Adafruit VL53L0X** (đã thử bản 1.2.5) cùng thư viện phụ thuộc Adafruit BusIO. Các thư viện còn lại có sẵn trong gói esp32.
3. Board **ESP32 Dev Module**. Partition Scheme để mặc định **Default 4MB with spiffs**, vì log lượt chạy cần vùng nhớ này.
4. Chọn cổng CH340 hoặc CP210x rồi nạp. Serial Monitor đặt **115200 baud**.

Hai bản dùng chung chỗ lưu ngưỡng cảm biến, nên đổi qua lại không bắt buộc calib lại. Lần đầu chạy v6.4, log của bản vòng loại trong Flash bị xóa; cần thì lấy ra trước.

## Nút và LED

| Thao tác | Kết quả |
| --- | --- |
| Bấm ngắn START khi xe chờ | Chạy sau 0,25 giây |
| Bấm START khi đang chạy | Dừng |
| Bấm START sau khi xe tự dừng | Về trạng thái chờ; bấm lần nữa mới chạy |
| Giữ START từ 0,9 giây, hoặc bấm nút BOOT | Calib 2,4 giây |
| Bấm MODE khi xe đứng yên | Chuyển cấp tốc độ, tự lưu |

| LED | Ý nghĩa |
| --- | --- |
| Nháy 1–4 lần | Cấp tốc độ vừa chọn |
| Nháy nhanh | Sắp chạy, đang calib hoặc đang né vật cản |
| Sáng liền | Đang chạy; khi đứng yên nghĩa là ToF thấy vật ở gần |
| Nháy đều, chậm | Dừng khẩn cấp, ví dụ mất line quá 500 mm |
| Nháy rất nhanh rồi sáng 1 giây sau khi dừng (v6.4) | Đang lưu log, sáng 1 giây là xong |

## Lệnh Serial

Chỉ nhận lệnh khi xe đứng yên.

| Lệnh | Tác dụng | Bản |
| --- | --- | --- |
| `status` | In cấp tốc độ, trạng thái, ToF | Cả hai |
| `mode1` … `mode4` | Chọn cấp tốc độ | Cả hai |
| `save` | Lưu cấu hình hiện tại | Cả hai |
| `tof` | Bật/tắt in khoảng cách ToF | Cả hai |
| `live` | Bật/tắt in số liệu liên tục | Cả hai |
| `obscompa`, `obsany`, `obsoff` | Né vật cản chỉ ở đoạn compa / mọi chỗ để thử / tắt | Cả hai |
| `dump` | In log lượt gần nhất | Cả hai |
| `runs`, `dump <số>`, `logclear` | Liệt kê lượt đã lưu / in một lượt / xóa hết | v6.4 |
| `final` | Lượt chạy kế tiếp chỉ thử đoạn gờ và về đích | v6.4 |
| `bump0.40` | Đặt tốc độ qua gờ, từ 0,25 đến 0,50 m/s, tự nhớ (mặc định 0,46) | v6.4 |
| `redon`, `redoff` | Bật/tắt quỹ đạo tính sẵn qua chữ HUST | v6.4 |
| `mapon`, `mapoff` | Bật/tắt nhớ bản đồ | v6.4 |

`redoff`, `mapoff` và `obs…` trở về mặc định khi khởi động lại xe.

## Lấy log

1. Tắt pin, cắm USB, đóng Serial Monitor.
2. Chạy [`tools/lay_log/LayLog.bat`](../tools/lay_log/LayLog.bat). Script tự tìm cổng; muốn chỉ định thì chạy `LayLog.bat -Port COM5`.
3. File CSV nằm trong `tools/lay_log/logs/`, tên gồm số lượt, cấp tốc độ, kết quả và thời gian.

Các cột log của v6.4, ghi mỗi 20 ms:

| Cột | Ý nghĩa |
| --- | --- |
| `t_ms`, `dist` | Thời gian (ms), quãng đường theo encoder (mm) |
| `moc`, `route` | Mốc định vị đang dùng và quãng đường tính từ mốc đó (mm) |
| `pos` | Vị trí line; 1000 ứng với 12 mm, dương là line ở bên phải xe |
| `vL`, `vR` / `cL`, `cR` | Tốc độ bánh đo được / tốc độ lệnh (mm/s) |
| `pwmL`, `pwmR` | PWM, thang 1023 |
| `yaw` | Góc quay theo encoder (độ), dương là rẽ phải |
| `tof` | Khoảng cách ToF (mm), 9999 là không thấy |
| `eyes` | 8 mắt S0…S7, mỗi mắt một chữ số hex, càng lớn càng thấy vạch |
| `st` | Trạng thái: 2 chạy, 3 qua giao cắt, 4 mất line, 5 dừng khẩn cấp, 6 vượt khoảng đứt, 7 về đích, 8 né vật cản, 9 đoạn cuối, 10 qua chữ HUST |
| `act` | Số mắt đang thấy vạch |
| `flags`, `zone` | Cờ nội bộ của bộ dò line và bản đồ (hex) |
| `dt_us` | Chu kỳ điều khiển dài nhất giữa hai mẫu (µs) |

## Thông số hay chỉnh

Tất cả nằm ở phần đầu file `.ino`.

| Hằng số | Giá trị v6.4 | Khi nào cần sửa |
| --- | --- | --- |
| `SWAP_LR_MOTOR_AND_ENC` | 1 | Đặt 0 nếu cụm motor + encoder trái/phải cắm đúng cổng, không chéo |
| `SENSOR_BAR_LENGTH_MM` | 100,5 | Đổi vị trí gá cảm biến |
| `WHEEL_DIAMETER_MM` | 68 | Đổi bánh |
| `MOTOR_DEADZONE_PWM`, `MOTOR_KV_FF` | 110, 450 | Đổi motor hoặc điện áp pin |
| `SPEED_PROFILES` | 4 cấp | Chỉnh tốc độ, độ bám line từng cấp |
| `TOF_OFFSET_MM` | −20 | Số đo ToF lệch so với thước |
| `OBSTACLE_TRIGGER_MM` | 205 | Xe né vật quá sớm hoặc quá muộn |
