# Robot hình người di chuyển bằng bánh xe cho nhiệm vụ vận chuyển hàng hóa

```
https://drive.google.com/drive/folders/10CUM6o6YueK0pD8v-tGPMzv80RCb-_vK?usp=sharing
```

# Chương 1
Đề tài xuất phát từ quá trình thực tập tại Tổng Công ty Sản xuất Thiết bị Viettel (VMC). Tại dây chuyền SMT, sau mỗi chu kỳ sản xuất, công nhân phải liên tục mang các khay magazine từ cuối chuyền quay về đầu chuyền. Công việc này lặp lại thường xuyên, tốn nhân lực và thời gian.
Từ bài toán đó, em đặt mục tiêu xây dựng một mô hình robot tự hành kết hợp tay gắp có khả năng di chuyển, nhận diện, gắp và vận chuyển hàng hóa — trong phạm vi thử nghiệm được mô hình hóa bằng thùng carton tiêu chuẩn — đi qua 3 bước: thiết kế chế tạo, mô phỏng trên ROS 2, và triển khai thực nghiệm trên phần cứng thật.

# Chương 2
## Slide 4
Robot được thiết kế cho nhiệm vụ của bài toán gắp và thả vật. Thực hiện 5 bước tuần tự: Đầu tiên là đi đến vị trí lấy hàng, nhận diện thùng hàng, cơ cấu nâng hạ thực hiện gắp thùng hàng, sau đó robot mang thùng hàng đến vị trí chỉ định và đặt thùng hàng xuống. 
Đối tượng thử nghiệm là thùng carton kích thước tối đa 30 × 30 × 40 cm, khối lượng dưới 3 kg

## Slide 5
Robot được thiết kế theo cấu hình thân trên honhf người kết hợp với đé bánh xe vi sai, cho trọng lượng tổng thể là trên 10kg, cùng với vận tốc được cấu hình ở mức 0,12 m/s — tối đa 0,15 m/s

## Slide 6
Toàn bộ khung và các chi tiết của Robot được thiết kế trên phần mềm solidworks trước khi được đặt làm gia công, lắp ráp. 
Thân trên của Robot sử dụng chất liệu nhựa in3d, được thiết kế 2 cánh tay ở 2 bên, mỗi cánh tay có 2 bậc tự do và sử dụng động cơ servo cho cơ cấu gắp vật. Toàn bộ cơ cấu có tổng trọng lượng là 1,5kg.
Cơ cấu thực hiện nâng hạ tay gắp là cơ cấu dây đai dùng động cơ giảm tốc JGB37-520 bản 60 vòng/phút
Phần khung gầm dùng nhôm định hình 20 × 20 mm với hai bánh chủ động và một bánh dẫn hướng tự do.

## Slide 7
Hệ thống điện của Robot được chia thành 2 khối độc lập, ở khối xử lý, các thiết bị camera, lidar được kết nối với raspberrypi thông qua cổng usb cho quá trình xử lý môi trường. 

Các dữ liệu được raspberrypi xử lý và gửi xuống khối chấp hành của arduino thứ nhất thông qua giao thức UART. Arduino thứ nhất nhận dữ liệu tùy theo dạng dữ liệu sẽ gửi về các thiết bị kết nối như module pcs hay arduino thứ 2 thông qua giao thức i2c.

## Slide 8
Khối chấp hành gồm có 2 arduino r3: Arduino thứ nhất nhận trực tiếp dữ liệu từ raspberrypi thông qua giao thức uart, đồng thời đảm nhận vai trò điều khiển các thiết bị nhu arduino thứ 2, động cơ nâng hạ, module pca điều khiển 4 servo và công tắc hành trình trên.
Arduino thứ 2 đảm nhận điều khiển di chuyển cho Robot với 2 động cơ giảm tốc JGB37, loại 110v/p có encoder. 

# Chương 3
## Slide 9
Từ mô hình SolidWorks, em xuất sang định dạng URDF để chạy trên Ubuntu 24.04, ROS 2 Jazzy và Gazebo Harmonic. Cây tọa độ bắt đầu từ base_footprint đến khung đế, chia nhánh tới 2 bánh chủ động, bánh dẫn hướng, cảm biến LiDAR 2D 360°, thân trên nâng hạ và 2 cánh tay 2 bậc tự do cùng Camera RGB nghiêng xuống 20 độ

## Slide 10
Để nhận diện thùng carton, em chọn YOLOv8n — phiên bản nhẹ khoảng 3,2 triệu tham số, phù hợp chạy trên máy tính nhúng. Mô hình được huấn luyện chuyển giao 100 epoch trên tập dữ liệu Cardboard Box Detection gồm 833 ảnh từ Roboflow

## Slide 11
Kết quả sau 100 epoch cho thấy các hàm mất mát giảm và hội tụ ổn định. Trên tập kiểm định, mô hình đạt Precision 0,90, Recall 0,86, mAP@50 đạt 0,92 và mAP@50–95 đạt 0,74. Ở giai đoạn thử nghiệm webcam, em kết hợp thêm theo dõi ByteTrack; còn trong mô phỏng gắp hàng em kết hợp kiểm chứng CLIP để giảm nhận diện nhầm.

## Slide 12
Tiếp theo, để kiểm chứng khả năng định vị và dẫn đường, em dựng một môi trường mê cung kích thước khoảng 10 × 9,5 m với các hành lang hẹp và ngã rẽ trong Gazebo.

## Slide 13
“Robot được điều khiển qua bảng điều khiển mặc định của ros2 kết hợp gói slam_toolbox và LiDAR 2D. Nhờ đồ thị tư thế, so khớp quét và đóng vòng, robot dựng thành công bản đồ lưới chiếm dụng và lưu lại bằng map_saver_cli để phục vụ điều hướng

## Slide 14
Trên bản đồ đã lưu, em tích hợp Nav2 với định vị hạt AMCL, bản đồ chi phí Costmap 2D, Planner Server và bộ điều khiển cục bộ MPPI. Như trên hình, robot tự tìm đường cong an toàn tránh tường để tiến tới mục tiêu; đi kèm là Velocity Smoother làm mượt tốc độ và Collision Monitor ngăn va chạm.

## Slide 15

Tiếp theo, em xin trình bày quy trình điều khiển và mô phỏng chuyển động tự động của robot trên ROS 2 và Gazebo Harmonic.

Đầu tiên, hệ thống khởi tạo môi trường mô phỏng, nạp mô hình robot từ URDF với cấu hình truyền động vi sai Differential Drive, sau đó khởi tạo hệ thống điều hướng Nav2.

Khi nhận được tọa độ mục tiêu từ RViz, Planner Server sẽ tính toán đường đi. Tiếp theo, Controller Server sử dụng thuật toán MPPI để tính toán vận tốc tuyến tính và vận tốc góc cho robot. Các lệnh vận tốc được giới hạn và làm mượt thông qua Velocity Smoother, đồng thời Collision Monitor giám sát nguy cơ va chạm trước khi xuất lệnh điều khiển /cmd_vel.

Gazebo tiếp nhận lệnh, tính toán động học và điều khiển hai bánh xe để mô phỏng chuyển động thực tế.

Song song đó, hệ thống thu thập tốc độ quay của bánh xe, tính toán Odometry để cập nhật vị trí, góc hướng và vận tốc robot, sau đó gửi dữ liệu về Nav2 với tần số 50 Hz.

Quá trình này được lặp lại liên tục cho đến khi robot đến vị trí mục tiêu và kết thúc điều hướng


## Slide 16
Khi kết hợp toàn bộ chuỗi nhiệm vụ qua topic /pick_box_request, robot tự động đi tới gần hộp bằng Nav2, căn giữa hộp trong khung ảnh qua 3 khung hình liên tiếp, tiến vào bằng LiDAR ở ngưỡng 0,35 m rồi đi nốt 0,14 m theo Odometry trước khi hạ thân, kẹp và nâng hộp. Trong 20 lần chạy thử mô phỏng, robot hoàn thành 18/20 lần — đạt 90%

## Slide 17
Đây là lưu đồ chi tiết của toàn bộ chu trình 

Đầu tiên, sau khi nhận tọa độ, góc hướng qua /pick_box_request, hệ thống khởi tạo Nav2 đưa robot tới đích; nếu chưa tới sẽ tự lùi và xoay phục hồi.   

Thứ hai, nhận diện: camera RGB thu ảnh, YOLOv8 phát hiện thùng, CLIP xác minh hợp lệ, rồi robot xoay căn giữa tâm thùng và xác nhận trong 3 khung hình liên tiếp.   

Thứ ba, tiếp cận: robot tiến bằng LiDAR đến khi khoảng cách không quá 0,35 m, dừng rồi đi tiếp 0,14 m bằng Odometry tới vị trí gắp.  

Cuối cùng, thao tác gắp: robot mở hai tay, hạ thân trên, đóng tay kẹp thùng rồi nâng lên, công bố kết quả /pick_box_result và kết thúc. 

# Chương 4

## Slide 18
Chuyển sang phần cứng thực tế, robot đã được lắp ráp hoàn thiện theo đúng thiết kế CAD. LiDAR LD14 đặt ở độ cao 15 cm để quét thoáng không bị che khuất. Hai Arduino đặt trong hộp nhựa tách riêng, bọc dây chống nhiễu, giới hạn chiều dài dây I2C/UART dưới 20 cm và tách đường nguồn 5V – 12V. Mặt trên hộp điện có công tắc núm xoay và nút dừng khẩn cấp Emergency Stop đảm bảo an toàn khi thử nghiệm.

## Slide 19
Trên Raspberry Pi chạy Ubuntu 24.04 và ROS 2 Jazzy, Em tạo các chương trình để điều khiển bao gồm chương trình giao tiếp của raspberry với arduino, chương trình điều hướng tự động trong bản đồ và chương trình gửi lệnh thực hiện gắp thả

Quá trình đầu tiên là tạo chương trình giao tiếp. 

Đầu tiên, khởi tạo: hệ thống đọc cấu hình, mở cổng Serial; nếu lỗi sẽ báo và kết thúc, thành công thì chờ 2 giây, xóa bộ đệm cũ rồi tạo các kênh giao tiếp dữ liệu.   

Thứ hai, vòng lặp xử lý song song gồm ba luồng: nhận lệnh di chuyển để giới hạn tốc độ và lưu thời gian; kiểm tra lệnh tay gắp hợp lệ trước khi gửi xuống hoặc cảnh báo bỏ qua; và chu kỳ chính 20 Hz. Ở mỗi chu kỳ, nếu mất lệnh quá 0,3 giây hệ thống sẽ đặt vận tốc về 0, sau đó cân bằng bánh xe, bù vùng chết rồi gửi lệnh; khi có phản hồi sẽ báo trạng thái tay gắp và tính, xuất vị trí từ encoder.   

Cuối cùng, khi dừng chương trình: hệ thống gửi lệnh dừng động cơ 3 lần rồi đóng cổng Serial.   


## Slide 20

Cho chương trình điều hướng Robot tự động với nav2

Đầu tiên, chuẩn bị cấu hình: chương trình xác định đường dẫn package, lấy URDF, bản đồ mặc định, file tham số Nav2 và cấu hình RViz, rồi khai báo năm tham số launch gồm map, params_file, use_sim_time, autostart và use_rviz.   

Thứ hai, công bố mô hình: hệ thống đọc nội dung file URDF và khởi chạy Robot State Publisher để công bố mô tả robot và TF.   

Thứ ba, kích hoạt Nav2: chương trình khởi chạy Nav2, nạp bản đồ cùng tham số cấu hình, khởi tạo các node rồi kích hoạt tự động.   

Cuối cùng, tùy chọn hiển thị: nếu use_rviz bằng true thì mở RViz2, ngược lại sẽ bỏ qua; sau đó hệ thống sẵn sàng điều hướng và kết thúc quá trình khởi tạo.

## Slide 21
Chương trình cuối cùng cần thiết lập trên pi là chương trình ra lânhj để tự động làm nhiệm vụ 

Đầu tiên, khởi tạo: hệ thống bật ROS 2, tạo nút nhiệm vụ, đọc tham số, thiết lập giao tiếp, QoS, TF và nhận dữ liệu LiDAR, Odometry, AMCL cùng trạng thái cơ cấu gắp.   

Thứ hai, tiếp cận: sau khi AMCL hợp lệ và Nav2 sẵn sàng, robot đến POS1, ổn định và căn chỉnh hướng; camera cùng mô hình YOLO phát hiện thùng, rồi LiDAR dẫn robot tiến thẳng tới khoảng cách tiếp cận.   

Thứ ba, chuyển hàng: robot gửi lệnh PICK để gắp thùng, di chuyển sang POS2, ổn định và căn chỉnh lại hướng.   

Cuối cùng, hoàn tất: robot gửi lệnh RELEASE để thả vật thể rồi dừng lại. Nếu bất kỳ bước kiểm tra nào thất bại hoặc hết thời gian chờ, chương trình sẽ kết thúc do lỗi. 

## Slide 22

Ở khối xử lý được vận hành bởi 2 vi xử lý Raspberrypi. Chương trình Arduino thứ nhất đảm nhận xử lý thân trên tay gắp và động cơ nâng hạ

Đầu tiên, khởi tạo: hệ thống cấu hình GPIO, UART, I2C, khởi tạo và kiểm tra PCA9685, đưa 4 servo về HOME, xóa dữ liệu UART cũ rồi báo READY.   

Thứ hai, trong vòng lặp, chương trình đọc UART từ Raspberry Pi, cập nhật servo và tiến trình tác vụ. Nếu có lệnh, hệ thống xử lý 7 mã: V tính vận tốc hai bánh gửi I2C, E bật/tắt động cơ, P kiểm tra điều kiện chạy PICK, R kiểm tra điều kiện chạy RELEASE, H về HOME, X dừng động cơ và hủy tác vụ, cùng G điều khiển servo thủ công.   

Cuối cùng, dù có lệnh hay không, chương trình đều kiểm tra UART timeout 3 giây để đặt vận tốc hai bánh bằng 0, gửi lại vận tốc qua I2C mỗi 100 ms, đồng thời đọc encoder và gửi Telemetry mỗi 50 ms.

## Slide 23

Arduino thứ 2 nhận lệnh để điều khiển từ Arduino thứ nhất thông qua giao thức i2c. Chương trình xử lý tín hiệu được tạo như sau:

Đầu tiên là khởi tạo: hệ thống mở Serial, cấu hình chân motor và dừng động cơ; gắn ngắt encoder ở chân 2 và 3; bật Timer2 tạo PWM phần mềm; khởi tạo I2C địa chỉ 0x08 rồi báo READY.   

Thứ hai là vòng lặp chính: mỗi lượt sẽ kiểm tra thông điệp I2C mới để in lệnh nhận được; nếu không có, cứ mỗi 500 ms sẽ in tổng xung encoder khi thay đổi, rồi gọi updateMotors().   

Cuối cùng là cập nhật động cơ: sau khi đọc encoder, cứ mỗi 20 ms hệ thống kiểm tra kết nối I2C — chưa kết nối sẽ dừng và reset; nếu lệnh cuối quá 500 ms sẽ đưa mục tiêu về 0 và cảnh báo. Tiếp đó, chương trình đọc mục tiêu, tính và xuất PWM cho hai bánh, đồng thời in thông số điều khiển mỗi 500 ms khi có lệnh khác 0.  

## Slide 24
Khi chạy thật, em gặp 3 sai lệch rõ rệt so với mô phỏng. Thứ nhất, robot đi lệch do chênh lệch đặc tính cơ khí hai động cơ — khắc phục bằng vòng PI + Feedforward trên Arduino 2. Thứ hai, có sai số truyền động lớn: ROS 2 báo quay 186° nhưng thực tế chỉ quay 90°, báo đi 2,5 m nhưng thực tế đi 1,0 m. Em đã quay chuẩn 5 vòng mỗi bánh để đo kiểm encoder và cập nhật lại hệ số tỉ lệ trong serial_bridge.py. Thứ ba, hiệu chỉnh lại vị trí LiDAR trong URDF và góc nghiêng camera. Sau hiệu chỉnh, bản đồ quét thực tế thu được rõ nét như hình bên dưới.

## Slide 25
Trong thử nghiệm tích hợp lấy và giao hàng thực tế, em lấy tọa độ chính xác hai điểm qua lệnh ros2 topic echo /amcl_pose --once, rồi kích hoạt chu trình tự động. Kết quả: robot hoàn thành 8/10 lần thử — đạt tỷ lệ 80%.

Như trên log terminal thực nghiệm, robot đi từ điểm lấy đến điểm giao trong khoảng 31 giây, dừng cách tâm mục tiêu 0,18 m, căn chỉnh góc lệch còn +0,064 rad (khoảng 3,7°), thả hàng an toàn và xuất trạng thái MISSION COMPLETE — tổng thời gian pha vận chuyển và thả khoảng 54 giây

## Slide 26 

Đối chiếu giữa mô phỏng và thực tế, toàn bộ kiến trúc ROS 2 và logic điều hướng được tái sử dụng đồng bộ, tỷ lệ hoàn thành giảm nhẹ từ 90% xuống 80% do sai số cơ khí và điều kiện môi trường. Khác biệt lớn nhất là tốc độ nhận diện vì Raspberry Pi 4 không có GPU rời như laptop mô phỏng, nên em tối ưu bằng YOLOv8n để vẫn đảm bảo hoàn thành nhiệm vụ.


# Chương 5

## Slide 27
Đồ án đã hoàn thiện từ thiết kế 3D, chế tạo robot thực tế, mô phỏng ROS 2 đạt 90% đến vận hành tự động lấy – giao hàng thực tế đạt 80%, qua đó kiểm chứng thành công sự phối hợp liên ngành giữa cơ khí, điện tử và nền tảng ROS 2. Toàn bộ mã nguồn và thiết kế đã được em lưu trữ trên GitHub.

Về hạn chế, tải trọng hiện tại vẫn dưới 3 kg, và người vận hành còn phải đặt lại vị trí ban đầu thủ công bằng 2D Pose Estimate trên RViz mỗi khi khởi động — đây cũng chính là nguyên nhân gây ra 2 lần gắp lỗi khi thử nghiệm.

Trong tương lai, em hướng tới tích hợp thêm cảm biến để định vị và tránh vật cản tốt hơn, tăng bậc tự do cho tay gắp, đồng thời xây dựng giao diện điều khiển trực quan thay cho RViz.

Em xin chân thành cảm ơn quý thầy cô đã lắng nghe và rất mong nhận được ý kiến đóng góp từ Hội đồng.