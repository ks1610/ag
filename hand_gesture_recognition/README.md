# Hand Gesture Recognition

Nhận diện năm cử chỉ bằng OpenCV và MediaPipe Hands:

- `WAVE`: bàn tay mở, cổ tay chuyển động ngang và đổi hướng lặp lại.
- `FIST`: bốn ngón co, ngón cái không mở rộng.
- `THUMBS_UP`: bốn ngón co, ngón cái duỗi hướng lên.
- `OPEN_PALM`: bốn ngón duỗi và ngón cái mở.
- `COME_HERE`: bốn ngón lặp lại chu kỳ duỗi ra rồi co vào.

## Cài đặt Windows

```powershell
py -3.10 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

Nếu đã có `.venv`, kích hoạt môi trường đó rồi cài thư viện bằng `python -m pip`.

## Chạy

```powershell
python main.py
```

Nhấn `Q` hoặc `ESC` để thoát. Nếu camera không mở, đổi `CAMERA_INDEX` trong `config.py`.

## Cấu trúc

```text
main.py
hand_detector.py
gesture_classifier.py
motion_analyzer.py
config.py
requirements.txt
README.md
```

## Nguyên lý

MediaPipe trả về 21 landmark. Chương trình lấy landmark cổ tay (điểm 0) làm gốc, tính tọa độ tương đối của các điểm và chuẩn hóa theo bề rộng lòng bàn tay (khoảng cách điểm 5–17). Các tư thế tĩnh được phân loại bằng góc khớp ngón tay. `WAVE` dùng quỹ đạo cổ tay trong hệ tọa độ ảnh gốc; không dùng tọa độ đã trừ cổ tay vì thao tác đó sẽ triệt tiêu chuyển động tổng thể của bàn tay. `COME_HERE` theo dõi chu kỳ duỗi–co của các ngón qua nhiều khung hình.

Chương trình hiện nhận diện một bàn tay và chưa kết nối ROS 2. Các ngưỡng có thể cần hiệu chỉnh theo góc camera, ánh sáng và khoảng cách bàn tay.
