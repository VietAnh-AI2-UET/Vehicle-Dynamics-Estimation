# Độ chính xác và độ ổn định của nhận biết hands-on trong mô phỏng M9

## Phạm vi có thể nghiệm thu ngày 27-11-2026

Có thể chốt bản UI local làm mốc đối chiếu cho hands-on trên M10 và chuyển sang hạng mục khác. Bằng chứng hiện có đáp ứng mục tiêu báo nhầm gộp dưới 1% và cả hai lần đặt tay trong demo chuẩn đều đạt 200 ms. Trên 64 ca mới, 10/164 sự kiện đặt tay vượt 200 ms. Vì vậy phần (e) còn mở về độ trễ trên toàn bộ sự kiện.

FR-E4 còn yêu cầu nhận biết người lái giành quyền điều khiển (override). Bản M10 đã bổ sung cờ thử nghiệm cho log có mô-men giữ làn đồng bộ. Tiêu chí nghiệm thu chính thức còn mở. Với FR-E3, bộ độc lập đã kiểm tra phép trừ ba thành phần theo AC-09, còn đường UI M10 ước lượng từ cân bằng mô-men phía vô-lăng. Hồ sơ nghiệm thu cần ghi rõ phương trình áp dụng và xác nhận cách ánh xạ yêu cầu vào đường chạy UI. Đợt rà soát chạy lại 166 kiểm thử đạt, gồm bộ mô-men M9 độc lập và hai kiểm thử AC-10 về ổn định giữ làn và tương tác người lái–EPS. [Yêu cầu FR-E3/FR-E4](VDE-PRD-ENG.md) · [Bàn giao override](m9-override-handover.md)

## Bản dùng trong UI từ ngày 27-11-2026

Tab (e) dùng hai bộ trọng số đã huấn luyện của M10 cho replay mô phỏng vòng kín ở ngưỡng mặc định. Bản ngày 27-11 giảm điều kiện vào ON xuống ba mẫu liên tiếp có điểm tiếp xúc ≥0,90, độ lớn của mô-men trung bình 5 mẫu ≥0,16 Nm và điểm nhả <0,10. Sau khi ra OFF, bộ phân loại chờ ít nhất 11 bước mẫu trước khi quay lại ON. Nhánh nhận biết nhả chờ hai mẫu xác nhận, với đường thoát sớm khi bằng chứng nhả mạnh. Mỗi đoạn tín hiệu đủ điều kiện sau gián đoạn được xử lý bằng lịch sử mới. Chỉnh ngưỡng tùy chọn trong UI sẽ kích hoạt bộ phân loại theo mô-men.

Chọn cấu hình trên 96 ca cũ và bản nhiễu cùng ca. Sau khi khóa cấu hình, kiểm tra 64 ca mới (seed 113000–113063), cùng 64 bản ghép nhiễu tốc độ vô-lăng 0,25°/s (seed 173000–173063). So sánh dưới đây dùng cùng các ca mới và cùng định nghĩa chỉ tiêu ở phần sau.

| Trên 64 ca mới | Theo mô-men | Bản thử 26-11 | Bản UI 27-11 | Bản UI 27-11 thêm nhiễu |
|---|---:|---:|---:|---:|
| Báo ON nhầm | 3,367% | 0,470% | 0,556% | 0,580% |
| Báo ON nhầm riêng 48 ca có nhả | 4,592% | 0,641% | 0,759% | 0,791% |
| Bỏ sót khi đặt tay | 22,705% | 6,931% | 5,460% | 6,867% |
| Xung ngắn ≤100 ms | 1 | 52 | 22 | 15 |
| Phát hiện đặt tay ≤200 ms | 58/164 | 151/164 | 154/164 | 155/164 |
| Độ trễ đặt tay P50 / P95 | 220 / 1.084 ms | 110 / 260 ms | 90 / 227 ms | 90 / 225,5 ms |
| Độ trễ nhả tay P50 / lớn nhất | 240 / 650 ms | 30 / 90 ms | 40 / 500 ms | 40 / 500 ms |

Độ phủ là 99,975%. Bản UI giữ tỷ lệ báo nhầm gộp dưới 1% và giảm bỏ sót, xung ngắn và độ trễ đặt tay so với bản thử 26-11. Báo nhầm nhích lên và đuôi độ trễ nhả dài hơn. Có 44/48 ca hỗn hợp đạt dưới 1% khi chấm riêng, ca xấu nhất đạt 4,30%. Mười lần đặt tay vượt 200 ms. Phạm vi sử dụng đã kiểm tra là mô phỏng M10. [CSV từng ca](../benchmarks/m9_hands_on_study/ui_ui_validation_cases.csv) · [Tổng hợp khi thêm nhiễu](../benchmarks/m9_hands_on_study/ui_ui_validation_noise_summary.csv)

Để tái lập, từ gốc repo chạy `release_trials.py ui_validation ui_validation_noise --workers 1` và `ui_validation.py validate` trong thư mục `benchmarks/m9_hands_on_study` bằng Python của dự án. Mở demo bằng `python -m script.app --driver-demo --port 8067`. Nút **Lần nhả đầu** phóng vùng 24,75–25,50 s trên ca chuẩn. M9 nhận ra hai lần đặt tay ở 3,09 và 31,07 s, và nhả ở 25,03 s. Trong 900 mẫu nhãn OFF có 3 mẫu báo ON. Trong 3.101 mẫu nhãn ON có 29 mẫu báo OFF. [Kết quả ca chuẩn](../benchmarks/m9_hands_on_study/ui_standard_cases.csv)

## Thí nghiệm ngày 26-11-2026

**Ghi nhận ngày 26-11-2026, Member B, phần (e).** Trên 96 ca M10 mới, bộ phân loại thử nghiệm báo ON trong 767/196.654 mẫu có nhãn OFF (0,390%). Riêng 72 ca có sự kiện nhả tay đạt 0,524%. Bộ phân loại phát hiện đủ 242 lần đặt tay, trong đó 221 lần có độ trễ ≤200 ms. Các số liệu này áp dụng cho replay mô phỏng chạy local. Tab (e) của ứng dụng vẫn dùng bộ phân loại ghi là **UI** trong các bảng. [Mục tiêu của PRD](VDE-PRD-ENG.md)

## Thiết kế phép thử

M10 chạy vòng kín người lái – EPS – xe ở 100 Hz, mỗi ca dài 40 s với 4.001 mẫu. Các ca thay đổi tốc độ 60–90 km/h, bán kính cong 230–600 m, vị trí bắt đầu cong, độ lệch làn, hệ số trợ lực, độ cứng và độ giảm chấn của tay, hằng số thời gian nắm/nhả 55–160 ms và nhiễu mô-men 0,012–0,050 Nm. Trong các ca có chuyển trạng thái nhiều lần, trạng thái đầu được lấy ngẫu nhiên và mỗi đoạn kéo dài 2,5–9 s. Nhãn là **lệnh đặt/nhả tay** của M10. Lực liên kết của tay suy giảm dần sau lệnh nhả nên độ trễ ở đây đo từ thời điểm phát lệnh. [Bộ sinh ca](../benchmarks/m9_hands_on_study/research_release.py) · [Mô hình vòng kín](../script/sim/closed_loop.py)

| Tập | Vai trò |
|---|---|
| 128 ca, seed 12000–12127 | Huấn luyện hai mạng. Bộ nhận biết tiếp xúc dùng lại trọng số của vòng trước. Bộ nhận biết nhả tay mới dùng cùng tập huấn luyện. |
| 64 ca, seed 31000–31063 | Chẩn đoán 7 ca trượt và chọn quy tắc chuyển trạng thái. Tập từng dùng để kiểm tra ở vòng trước, nay tính là dữ liệu phát triển. |
| 96 ca, seed 61000–61095 | Xác nhận sau khi khóa trọng số và quy tắc. Gồm 72 ca có nhả, 12 ca đặt tay rồi giữ, 12 ca luôn buông. |
| Bản nhiễu của 96 ca | Cùng vật lý và lịch thao tác, thêm nhiễu Gaussian vào tốc độ vô-lăng, độ lệch chuẩn 0,25°/s, seed 97000–97095. Đây là phép so sánh theo cặp. |

## Phương pháp và căn cứ lựa chọn

Đầu vào là mô-men người lái do M9 ước lượng từ cảm biến thanh xoắn và động học vô-lăng, cùng vận tốc góc vô-lăng. Mô hình tiếp xúc dùng 36 đặc trưng từ các cửa sổ quá khứ 3, 7, 15 và 32 mẫu. Đại lượng `T + 30·θ + ω` dựa trên mô hình tay lò xo – giảm chấn danh định. Chỉ các biến thiên của đại lượng này đi vào mạng. Bộ nhận biết nhả bổ sung 36 đặc trưng từ biến thiên mô-men, vận tốc và đại lượng trên ở các khoảng 2, 4, 8, 14 mẫu. Hai mạng có các lớp ẩn 40 và 20 phần tử. Mạng thứ hai học nhãn dương ở mẫu thứ 2 đến 34 sau lệnh nhả. Khi suy luận, cả hai mạng chỉ đọc tín hiệu hiện tại và quá khứ. [Đặc trưng tiếp xúc và huấn luyện](../benchmarks/m9_hands_on_study/learn_release.py) · [Bộ nhận biết nhả và quyết định ON/OFF](../benchmarks/m9_hands_on_study/stability_study.py)

Ở 7 ca trượt cũ, 159/184 mẫu báo nhầm nằm trong 100 ms đầu sau lệnh nhả, 24 mẫu ở 100–240 ms và 1 mẫu ở 250 ms trở đi. Cấu hình chọn yêu cầu 5 mẫu liên tiếp có bằng chứng đặt tay đủ mạnh để vào ON. Để rời ON, bộ phân loại kết hợp điểm nhả với điểm tiếp xúc hiện tại, dùng ngưỡng 0,30. Khi bằng chứng yếu hơn, một nhánh theo dõi điểm tiếp xúc thấp trong 12 mẫu. Hai đường thoát khác xử lý chuyển động phù hợp với nhả và điểm tiếp xúc rất thấp. Trên bộ phát triển, ngưỡng 0,20 cho ít báo nhầm hơn nhưng tạo 277 xung ngắn trên bản nhiễu, so với 110 ở ngưỡng 0,30 (cùng cấu hình 5/12). Ngưỡng 0,40 chỉ còn 40 xung nhưng số ca hỗn hợp đạt dưới 1% giảm từ 46 xuống 43 trên bản nhiễu. [Đối chiếu 7 ca](../benchmarks/m9_hands_on_study/seven_cases.csv) · [Các cấu hình đã thử](../benchmarks/m9_hands_on_study/stability_noisy_summary.csv)

Cách dùng ước lượng mô-men kết hợp ngưỡng và cửa sổ thời gian có tiền lệ trong nghiên cứu của Moreillon và cộng sự. Pyeon và cộng sự dùng dữ liệu xe và nhãn tiếp xúc điện dung để đánh giá cả thời điểm chuyển trạng thái. Các ngưỡng, trọng số và kết quả M10 ở đây được xác định trong dự án. [Moreillon và cộng sự, JTEKT, 2020](https://www.jtekt.co.jp/e/engineering-journal/1017/1017-06.html) · [Pyeon và cộng sự, Sensors, 2023](https://pmc.ncbi.nlm.nih.gov/articles/PMC9920238/)

## Chỉ tiêu và kết quả

Tỷ lệ báo nhầm bằng số mẫu vừa có nhãn OFF vừa được dự đoán ON, chia cho tổng số mẫu có nhãn OFF. Tỷ lệ bỏ sót dùng số mẫu dự đoán OFF trong khoảng nhãn ON chia cho tổng mẫu nhãn ON. Các tỷ lệ gộp được tính từ tổng số mẫu. Độ phủ được báo riêng và bằng 384.000/384.096 (99,975%) ở cả ba phương pháp trên mỗi bộ 96 ca. Độ trễ là thời gian tới mẫu đầu tiên khớp trạng thái mới trong cùng đoạn nhãn. P50 và P95 tính trên các sự kiện đã phát hiện. Cột “≤200 ms” dùng toàn bộ sự kiện đặt tay làm mẫu số.

Một lần đổi cờ là một chuyển đổi giữa hai mẫu hợp lệ liên tiếp. **Xung ngắn** là đoạn ON hoặc OFF dài ≤100 ms, nằm giữa hai đoạn có cùng dự đoán và nhãn tham chiếu giữ nguyên suốt khoảng đó. Tổng số đổi cờ cũng bao gồm các chuyển đổi đúng. Hai chỉ số này cần được đọc cùng nhau.

| 96 ca xác nhận | Báo nhầm | Báo nhầm riêng 72 ca có nhả | Bỏ sót | Đổi cờ | Xung ngắn | Đặt tay P50 / P95 | Đặt tay ≤200 ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| UI local | 2,719% | 3,657% | 21,676% | 1.240 | 3 | 210 / 1.150 ms | 86/242 |
| Bản thử trước | 0,474% | 0,637% | 17,756% | 1.977 | 233 | 220 / 1.150 ms | 85/242 |
| Bản mới | **0,390%** | **0,524%** | **6,605%** | **1.076** | **59** | **110 / 418 ms** | **221/242** |
| Bản mới, thêm nhiễu tốc độ | 0,386% | 0,519% | 8,651% | 1.560 | 200 | 110 / 397 ms | 222/242 |

Ở bản mới, 70/72 ca có nhả đạt dưới 1% khi chấm riêng. Ca 0 sai 25/2.013 mẫu (1,24%), ca 84 sai 44/2.126 mẫu (2,07%) và có một lần nhả trễ 350 ms. Toàn bộ 225 sự kiện nhả đều được phát hiện, với P50/P95 là 30/60 ms. Độ trễ đặt tay lớn nhất là 3.640 ms. Khi thêm nhiễu, 69/72 ca đạt dưới 1% và số xung ngắn của bản trước/bản mới là 441/200. Khoảng bootstrap 95% cho tỷ lệ báo nhầm gộp của 72 ca có nhả là 0,470–0,592%, lấy lại mẫu theo **ca** 10.000 lượt, seed 737. Khoảng này mô tả sự biến thiên trong họ mô phỏng M10 đã lấy mẫu. [Kết quả từng ca](../benchmarks/m9_hands_on_study/stability_confirmation.csv) · [Các ca ghép nhiễu](../benchmarks/m9_hands_on_study/stability_confirmation_noise.csv) · [Tử số, mẫu số và khoảng ước lượng](../benchmarks/m9_hands_on_study/mixed_uncertainty.csv)

![Phân bố tỷ lệ báo nhầm theo ca và độ trễ theo sự kiện trong tập xác nhận](../benchmarks/m9_hands_on_study/confirmation.png)

Đường chấm đánh dấu ngưỡng 1% và 200 ms. Biểu đồ bên phải hiển thị đến 600 ms, còn bảng CSV lưu cả các sự kiện lâu hơn và sự kiện bỏ lỡ.

Trên 7 ca mục tiêu của vòng trước, 6 ca hiện đạt dưới 1%. Ca 50 tăng từ 27 lên 28/1.961 mẫu và còn ở 1,43%. Trên CSV `lane_keep` chuẩn, bản mới sai 3/900 mẫu OFF (0,33%) và 39/3.101 mẫu ON (1,26%). Hai lần đặt tay ở giây 3 và 31 được nhận ra lần lượt sau 110 và 100 ms, lần nhả sau 30 ms. Dự đoán từ CSV xuất đã được đối chiếu từng mẫu với replay trực tiếp. [Cờ và nhãn từng mẫu của demo](../benchmarks/m9_hands_on_study/demo_flags.csv)

## Điều kiện sử dụng kết quả

Kết quả hỗ trợ tuyên bố **đạt mục tiêu báo nhầm gộp trên bộ xác nhận M10**. Có 21/242 sự kiện đặt tay vượt 200 ms. Bản mới còn tạo nhiều xung ngắn hơn UI local. Phạm vi đã kiểm tra là log liên tục của một họ mô hình lane keeping. Tình huống người lái tì tay rất nhẹ khi xe chạy thẳng có thể tạo cùng tín hiệu mô-men và vận tốc với buông tay. Việc đánh giá tiếp xúc vật lý trên xe cần nhãn tiếp xúc độc lập. Ưu tiên đối chiếu các sự kiện đặt tay muộn với biên độ mô-men và kiểm tra gián đoạn cảm biến trước khi cân nhắc đổi mặc định UI.

## Tái lập tại local

Môi trường đã chạy là Windows, Python 3.10.11, NumPy 1.26.4 và SciPy 1.15.3. Mã M9 và simulator trong working tree có chỉnh sửa trên nền Git `7f332e59b2cf0f906ac3d89292a9c7fbf610fd7d`. Dùng bảng SHA-256 để đối chiếu mã nguồn, cấu hình xe và hai tệp trọng số. Các tệp trong `benchmarks/m9_hands_on_study` lưu được cùng repo. Cache trace nằm trong `data/m9-hands-on-local/traces`. Bộ sinh dùng lại trace cùng tên nếu đã có. Dùng một checkout có mã nguồn khớp và cache trống để tái sinh từ đầu. [Dấu vân tay mã và trọng số](../benchmarks/m9_hands_on_study/source_hashes.csv)

Chạy từ thư mục gốc bằng PowerShell. Hai bộ trọng số đã đi kèm. Tùy chọn `--workers 1` chạy tuần tự.

```powershell
$study = 'benchmarks/m9_hands_on_study'
$python = '.\.venv\Scripts\python.exe'
& $python "$study/release_trials.py" standard test noisy confirmation confirmation_noise --workers 1
& $python "$study/stability_study.py" tune
& $python "$study/stability_study.py" confirm
& $python "$study/audit_stability.py"
& $python "$study/plot_confirmation.py"
& $python -m pytest -q tests/test_handwheel_torque.py tests/test_driver_ui.py
```

Nếu cần huấn luyện lại, sinh thêm nhóm `train`, chạy `learn_release.py train` rồi `stability_study.py train` trước khi chấm. Bước audit đối chiếu demo qua CSV và kiểm tra dự đoán trên 10 đoạn log bị cắt ở các thời điểm khác nhau. Cả 11 kiểm thử M9/UI hiện hành đã đạt. Nhóm kiểm thử này bảo vệ luồng đang dùng trong UI. Bằng chứng cho bản thử nằm trong các replay và phép đối chiếu riêng ở trên.
