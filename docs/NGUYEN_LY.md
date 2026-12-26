# Nguyên lý hoạt động (firmware v6.4)

```mermaid
flowchart LR
  A[8 mắt cảm biến] --> B[Vị trí line và trạng thái đoạn đường]
  E[Encoder] --> B
  T[VL53L0X] --> B
  B --> C[Chọn tốc độ và độ lái]
  C --> D[PI tốc độ từng bánh]
  E --> D
  D --> F[TB6612FNG và 2 motor]
```

Vòng trên chạy 1000 lần mỗi giây ở Core 1. Core 0 đọc VL53L0X, nút bấm và Serial ở 50 Hz, rồi lưu log vào Flash sau khi xe dừng, nên các việc này không làm chậm phần lái.

## Đọc vị trí line

- Mỗi mắt được chuẩn hóa về thang 0–1000 theo ngưỡng đen/trắng lấy lúc calib. Ngưỡng không tự thay đổi khi chạy, vì mũi xe nhấc lên ở gờ sẽ làm giá trị ADC vọt ra ngoài dải.
- Giá trị nền trắng được trừ đi trước khi tính trọng tâm, để vị trí line không bị kéo về giữa.
- Vị trí line là trung bình có trọng số của 8 mắt: ±500, ±1500, ±2500 cho hàng trước và ±4220 cho hai mắt cánh.
- Hai mắt cánh bị bỏ qua 36 mm sau vùng đảo màu và 46 mm sau vạch ngang, để không nhận nhầm vạch cũ.

## Lái và giữ tốc độ

- **Vòng ngoài (PD)**: từ độ lệch line tính ra chênh lệch tốc độ hai bánh. Lệch càng nhiều, hệ số lái càng lớn.
- **Vòng trong (PI)**: mỗi bánh tự bám tốc độ lệnh bằng encoder, có cộng sẵn lượng PWM dự đoán `110 + 450 × tốc độ (m/s)`.
- **Tốc độ nền** là giá trị nhỏ nhất trong các giới hạn: cấp tốc độ, độ lệch line, độ cong đường (gia tốc ngang tối đa của cấp đó) và giới hạn riêng của từng đoạn.
- **Lúc xuất phát**, tốc độ tăng dần và PWM bị giới hạn mức thay đổi để xe không bốc đầu.

## Nhớ bản đồ theo mốc

Encoder cộng dồn sai số theo quãng đường, nên xe không định vị bằng tổng quãng đường. Xe đặt lại gốc tại hai mốc dễ nhận: lúc ra khỏi tấm đảo màu và khe mất line cuối cùng. Từ mốc gần nhất, xe biết mình ở đoạn nào để tăng tốc trên đoạn thẳng và phanh trước cua.

Khi quay, bánh bị trượt nên góc tính từ encoder lớn hơn góc thật. Code dùng vệt bánh hiệu dụng 187 mm thay cho 155,3 mm để tính góc, và tự chỉnh lại mỗi lượt dựa trên ba cua đầu đã biết trước góc.

## Né vật cản

1. Chỉ tìm vật bằng ToF ở đoạn chéo dẫn vào vòng tròn R218, vì tia ToF đôi khi thấy mặt sân và dễ báo nhầm ở nơi khác.
2. Vật được coi là thật khi khoảng cách giảm đều theo quãng đường xe tiến, khoảng 1 mm cho mỗi 1 mm, hoặc khi đã rất gần.
3. Xe chạy lệch khỏi line 170 mm, qua vật 60 mm thì bắt đầu nhập lại. Vật ở đầu đoạn chéo thì né bên phải; vật gần vòng tròn thì né bên trái, phía trong vòng.
4. Né xong một vật thật thì khóa, không né lần hai.

**Khi không thấy vật nào ở đoạn chéo**, code coi như vật nằm trên cung tròn, nơi ToF không nhìn thấy. Xe rời line và cắt thẳng trong lòng vòng R218 sang phía ra. Điều này xảy ra cả khi sân không đặt vật cản, miễn là VL53L0X hoạt động và chế độ né đang bật. Lệnh `obsoff` tắt hành vi này cho tới lần khởi động sau. Thể lệ yêu cầu line luôn nằm dưới thân xe, nên cần hỏi trọng tài trước khi dùng ở lượt chính thức.

## Qua chữ HUST và về đích

Chữ HUST có nhiều nhánh nên xe không chọn đường bằng dò line. Xe đếm nhánh trên thanh ngang để tìm vách giữa U và S, rồi chạy theo quỹ đạo đã tính sẵn, góc bo tròn. Encoder cho biết vị trí, 8 mắt sửa sai lệch khi thấy vạch. Nếu mất dấu, xe quay về chế độ dò line thường.

Ở đoạn cuối, xe hãm còn 0,46 m/s trước gờ đầu tiên và giữ hướng bằng encoder khi mũi xe nảy lên. Qua gờ thứ năm, xe tăng lên 0,58 m/s, gặp ô Finish thì chạy thêm khoảng 206 mm và phanh.

## Thuật ngữ trong code

| Tên | Nghĩa |
| --- | --- |
| Compa | Đoạn chéo và vòng tròn R218 |
| Tổ ong | 3 ô lục giác |
| `ROUTE_RUN`, "đường đỏ" | Đoạn chạy theo quỹ đạo tính sẵn qua chữ HUST |
| `FINAL_RUN` | Đoạn 5 gờ giảm tốc tới Finish |
| `invD`, `gapD` | Quãng đường tính từ mốc đảo màu, từ mốc mất line |
| Hộp đen | Log 5 lượt chạy lưu trong Flash |
