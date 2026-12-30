# Micromouse Flood Fill + A* – Mysterious Maze 2026

Firmware cho xe giải mê cung dùng **UKMARSBOT v1.3a + Wall Sensor ADV v1.2 + Arduino Nano (ATmega328P)**.

## Tính năng

- **Lượt dò:** Flood Fill, đi từng ô, lưu bản đồ vào EEPROM.
- **Lượt chạy nhanh:** A* tìm đường tốn ít thời gian nhất trên các cạnh đã biết, có tính chi phí quay.
- Chọn chế độ bằng DIP switch, bấm nút để dừng khẩn cấp.
- Hiệu chuẩn cảm biến, encoder và trim động cơ qua Serial, không cần nạp lại code.
- Tự chỉnh vuông góc với tường trước.

## Biên dịch và nạp

Mở `MicromouseFloodFill/MicromouseFloodFill.ino` bằng Arduino IDE, chọn board **Arduino Nano**, rồi Upload. Hoặc:

```bash
arduino-cli compile -b arduino:avr:nano MicromouseFloodFill
```

Chương trình chỉ dùng `EEPROM` có sẵn trong Arduino AVR core. Bản hiện tại chiếm 24.204 byte flash (78%) và 1.575 byte RAM (76%).

## Sử dụng

Xem [HUONG_DAN.md](MicromouseFloodFill/HUONG_DAN.md): cách đặt xe, bảng chế độ DIP, quy trình hiệu chuẩn, lệnh Serial và nhật ký tinh chỉnh.

Các hằng số hiệu chuẩn được đo trên một xe cụ thể, nên cần hiệu chuẩn lại nếu dùng xe hoặc mê cung khác.
