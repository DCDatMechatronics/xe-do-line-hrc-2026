# Sa bàn và thể lệ

## Chung kết bảng sinh viên

Khổ 4000 × 3000 mm, vạch 18 ± 2 mm. Bản vẽ gốc: [Ck-sinh-vien.pdf](ban_to_chuc/Ck-sinh-vien.pdf).

![Sa bàn chung kết](assets/map_chung_ket_hrc_2026.png)

| Thứ tự | Đoạn | Kích thước trên bản vẽ | Cách xe xử lý (v6.4) |
| :---: | --- | --- | --- |
| 1 | Start, cua đầu | Ô 300 mm, R175 | Tăng tốc từ từ để không bốc đầu |
| 2 | Đảo màu | Dài 350 mm | Nhận nền đen rồi đảo cách đọc; qua một lần thì khóa lại |
| 3 | Cua, 3 ô lục giác | R175, 400 mm mỗi ô | Giới hạn tốc độ, giữ hướng rẽ ở từng ngã |
| 4 | Vành bánh răng | R18,2 – R89,2 | Hụt line thì xoay tìm lại ngay, không chạy thẳng |
| 5 | Mất line | Khe 50 mm | Giữ hướng để vượt khe |
| 6 | Vật cản Ø30, vòng tròn R218 | | Tìm vật bằng VL53L0X ở đoạn chéo, vòng qua rồi nhập lại line; không vào nhánh STOP. Xem [cách né vật cản](NGUYEN_LY.md#né-vật-cản) |
| 7 | Chữ HUST | Cao 720 mm | Đi theo quỹ đạo tính sẵn |
| 8 | 5 gờ giảm tốc | 250 × 18 mm, cách nhau 100 mm | Giữ 0,46 m/s, giữ hướng bằng encoder |
| 9 | Finish | Ô 300 mm | Hết vạch thì chạy thêm khoảng 206 mm rồi dừng |

Đường xe đi qua chữ HUST: thanh ngang trên cùng → rẽ xuống vách giữa U và S → đáy chữ U → chân phải chữ H → thanh ngang dưới của H → chân trái chữ H → đi xuống Finish.

## Vòng loại 19/12

![Sa bàn vòng loại](assets/map_vong_loai_19_12.png)

Bố cục giống chung kết. Khác biệt: không có vật cản Ø30, gờ giảm tốc rộng 300 mm thay vì 250 mm.

[`sa_ban_HRC_in_du_so_lieu.pdf`](ban_to_chuc/sa_ban_HRC_in_du_so_lieu.pdf) là một bản vẽ khác, tạo ngày 29/10/2026, có bố cục không giống hai sa bàn trên. Repo giữ lại để tham khảo.

## Các điểm chính trong thể lệ

Tóm tắt từ [thể lệ HRC 2026](ban_to_chuc/The_le_HRC_2026.pdf); khi có khác biệt, lấy bản của Ban Tổ chức và thông báo mới nhất làm chuẩn.

- Xe tối đa 250 × 250 mm, 5 kg; pin danh định không quá 12 V.
- Xe chạy hoàn toàn tự động. Sau khi đặt xe vào Start và trọng tài xác nhận, không được nạp lại code hay chỉnh thông số.
- Line phải luôn nằm dưới thân xe. Mất line quá 3 giây mà không tự trở lại được thì phải chạy lượt mới.
- Phải dừng gọn trong ô đích; qua cổng Finish mà không dừng đúng vùng thì lượt chạy chưa được công nhận.
- Chung kết có 3 lượt, tổng thời gian tối đa 3 phút. Xếp hạng theo **số lượt hoàn thành trước**, sau đó mới tới tổng thời gian. Vì vậy hoàn thành đủ 3 lượt quan trọng hơn một lượt thật nhanh.
