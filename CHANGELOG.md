# Lịch sử thay đổi

Firmware chung kết, tổng hợp từ ghi chú đầu file `Code_Do_ChungKet_v6_4.ino`.

## v6.4
- Vòng né vật cản rộng hơn: cách line 170 mm, qua vật 60 mm mới về.
- Bám line chặt hơn, hệ số lái tăng 18%.

## v6.3
Sửa theo log lượt 6 và 7 (25/12/2026): né xong vật thật, xe lại né một vật không có thật trên vòng R218 rồi văng ra.
- Né xong vật thật thì khóa hẳn; trên vòng tròn không kích hoạt theo ToF.
- Nhận vật cản theo độ dốc của khoảng cách, không chỉ so ngưỡng.

## v6.2
Sửa theo log lượt 5 (25/12/2026): xe chạm vật cản Ø30 rồi không về được line.
- Luồn ra êm, không đảo chiều bánh; đo lại góc quay bằng chính vạch line.
- Phát hiện vật sớm hơn (205 mm thay vì 160 mm).
- Kích né nhầm vẫn còn quyền né lần hai.
- Quỹ đạo qua chữ HUST chịu trượt bánh tốt hơn; cấp 3 và 4 nhanh hơn.

## v6.1
Sửa theo log 3 lượt chạy của v6 (25/12/2026).
- Không còn nhận mặt sân ở vành bánh răng là vật cản.
- Hụt line ở góc răng không bị coi là khe mất line.
- Trừ nền trắng trước khi tính vị trí line.
- Dùng vệt bánh hiệu dụng 187 mm khi tính góc, tự chỉnh mỗi lượt.

## v6
- Đi chữ HUST theo quỹ đạo tính sẵn.
- Điều khiển riêng cho 5 gờ giảm tốc và ô Finish.
- Né vật cản đặt ngẫu nhiên trên đoạn compa.
- Khóa nhận đảo màu sau khi qua tấm đen; khóa ngưỡng ADC khi chạy.
- Ghi log cả lượt, giữ 5 lượt gần nhất trong Flash.

## Vòng loại 19/12/2026
- `vong_loai_19_12_finalok`: bản chốt cho vòng loại.
