# Bàn giao nhận biết người lái can thiệp vào giữ làn

**Ngày 27-11-2026 · Member B · M9 / FR-E4.** Tab (e) có thể báo `Override = ON` khi người lái mô phỏng tác động đủ mạnh và đủ lâu theo hướng ngược mô-men giữ làn đang áp dụng. Kết quả dùng để quan sát và chấm replay. Bộ điều khiển EPS tiếp tục chạy chính sách giữ làn của kịch bản. Các ngưỡng dưới đây là lựa chọn tạm thời của dự án để nhóm nghiệm thu quyết định sau.

## Bản tối ưu đang chạy

Để vào ON, mô-men tay và LKA phải trái dấu, lần lượt đạt 2,0 và 0,6 Nm, hands-on bật và hướng lực tay ổn định trong **120 ms**. Tại thời điểm bật, mô-men tay phải đạt 2,6 Nm hoặc LKA đạt 1,5 Nm.

Sau khi xác nhận, ngưỡng duy trì là 1,0 Nm ở tay và 0,3 Nm ở LKA, với thời gian nhả 150 ms. Khi LKA vẫn chống lại hướng đã xác nhận từ 2,0 Nm trở lên, ngưỡng duy trì phía tay còn 0,5 Nm. Nếu tạm mất dấu hiệu giữ tay hoặc lực tay yếu đi, cờ có thể duy trì tối đa 1,0 s kể từ lần mất điều kiện, miễn là LKA vẫn chống mạnh và lực tay chưa đảo chiều tới 2,0 Nm. Nếu lực tay theo hướng đã xác nhận giảm ít nhất 3,0 Nm trong 60 ms ở hai mẫu liên tiếp và hiện còn tối đa 1,0 Nm, cờ tắt ngay. LKA bằng 0 làm cờ tắt ngay khi đầu vào hợp lệ. Thiếu đầu vào làm cờ về Unknown. Các ngưỡng do dự án chọn trên mô phỏng. [Bộ nhận biết](../vde/driver_override.py)

### Chẩn đoán và cách đọc UI

Trên demo 65 km/h của bản gốc, hai lần ngắt giữa thao tác xảy ra ở 10,88 và 21,91 s. Trong 150 ms dẫn tới mỗi lần ngắt, chỉ điều kiện hands-on bị mất. Mô-men tay và LKA vẫn thỏa điều kiện giữ. Hai lần tắt còn lại ở 13,11 và 24,17 s xảy ra sau khi lịch thao tác đã kết thúc. Cửa sổ trước lần tắt thứ nhất bắt đầu bằng mất hands-on, trước lần thứ hai bắt đầu bằng mất hands-on đồng thời lực tay yếu. Cả hai sau đó có đảo chiều lực tay. Trong các thời gian duy trì đã thử (0,55 đến 1,10 s), bản tối ưu dùng 1,0 s để giới hạn thời gian giữ khi thiếu bằng chứng mới.

Trên UI mới, cờ bật từ 10,37 đến trước 13,04 s và từ 21,45 đến trước 24,04 s. Đồ thị thứ tư có một đoạn vàng liên tục cho mỗi khoảng nét đứt. Bảng hiển thị hai mốc trễ. Từ lệnh đổi mục tiêu đến lần bật đầu là 370 và 450 ms. Từ lúc đo được lực đối kháng đến lần bật đầu là 350 và 190 ms. Mốc lực dùng để chấm là mẫu đầu của ít nhất ba mẫu liên tiếp cùng hướng lực tay, hai mô-men trái dấu, lực tay từ 1 Nm và LKA từ 0,1 Nm. Dòng cuối đo thời gian cờ còn bật liên tục sau khi lịch kết thúc (40 và 40 ms). Lịch tham chiếu chỉ dùng sau khi chạy bộ nhận biết.

### So sánh trên chín kịch bản gốc

| Chỉ số | Bản gốc | Bản tối ưu |
|---|---:|---:|
| Sự kiện có phát hiện | 8/8 | 8/8 |
| Bỏ sót trong khoảng có nhãn | 1.203/2.400 (50,13%) | 389/2.400 (16,21%) |
| Báo ON ngoài khoảng có nhãn | 194/27.209 (0,71%) | 77/27.209 (0,28%) |
| Độ trễ từ lệnh, trung vị (khoảng) | 510 (450–540) ms | 430 (370–460) ms |
| Số đoạn cờ ON trong toàn bộ chín log | 16 | 10 |

Ca 75 km/h còn một lần ngắt giữa thao tác thứ hai. Ca 85 km/h báo lại sau khi thao tác đã kết thúc trong 450 ms. Đợt báo nhầm 520 ms ở ca giữ làn chuẩn đã biến mất. Bốn ca đối chứng ghép cặp có 0 mẫu báo nhầm. Chạy demo bằng lệnh bên dưới với cổng 8069. Benchmark chạy cả chín ca gốc lẫn các ca bổ sung. [Bảng gốc](../benchmarks/m9_override_baseline.csv) · [Bảng tối ưu](../benchmarks/m9_override_results.csv)

### Kiểm tra bổ sung sau khi chọn ngưỡng

Với seed 1216, tốc độ 71 km/h, biên độ bằng 0,83 lần demo và lịch thao tác 8,5–10,5 s, 20–24,5 s, cả hai thao tác đều có một đoạn ON. Hai ca đối chứng bổ sung có 0 mẫu báo nhầm. Trong ca trả mục tiêu đột ngột, bản tối ưu bỏ sót 112/650 mẫu so với 324/650 ở bản gốc. Cờ còn bật 50 ms sau mỗi thao tác.

Trên cùng seed, khi cho mục tiêu trở dần về tâm bằng sáu bước cách nhau 100 ms, bản mới vẫn bỏ sót 112/650 mẫu, so với 357/650 ở bản gốc. Đổi lại, thời gian ON sau khi mục tiêu đã về tâm tăng từ 0/0 lên **470/350 ms**, tương ứng **82/2.551 mẫu báo nhầm (3,21%)**. Đây là ca cần giữ lại khi cải thiện điều kiện nhả. Mức 0,28% chỉ áp dụng cho chín ca gốc. Hai biến thể dùng cùng seed và hai thao tác nên chưa đủ để khái quát sang xe thực.

## Bản gốc trước tối ưu · Tín hiệu và quy tắc 100 Hz

| Thành phần | Cách sử dụng |
|---|---|
| Mô-men người lái | `T_driver` do M9 ước lượng ở vô-lăng từ tín hiệu đo và hiệu chuẩn M10. |
| Trạng thái tay | Dùng cờ hands-on cuối cùng của replay, kể cả khi người dùng chọn ngưỡng mô-men tùy chỉnh. |
| Mô-men giữ làn | Cột ego tùy chọn `Applied LKA overlay torque (Nm)`, chiều dương sang trái. Đây là phần giữ làn trong lệnh mô-tơ sau trễ EPS. Tổng `Steering motor torque` còn chứa trợ lực theo tay. Hai mô-men được so theo **dấu** và có ngưỡng độ lớn riêng ở từng trục. |
| Vào ON | Có hands-on, hai mô-men trái dấu, `abs(T_driver) ≥ 2,0 Nm`, `abs(T_LKA) ≥ 0,6 Nm`. Các điều kiện và chiều mô-men tay phải giữ liên tục **200 ms**. |
| Giữ và ra OFF | Duy trì khi còn hands-on, giữ chiều lực tay đã xác nhận, còn đối kháng và vượt ngưỡng duy trì **1,0 Nm** ở tay, **0,3 Nm** ở LKA (kể cả đúng ngưỡng). Mất điều kiện liên tục **150 ms** thì ra OFF. Lệnh LKA bằng 0 thì ra OFF ngay khi các đầu vào đã biết. |
| Unknown | Thiếu kênh LKA, mô-men tay hoặc trạng thái tay chưa xác định, số không hữu hạn hoặc gián đoạn nhịp xử lý sẽ xóa lịch sử bộ nhận biết. Log cũ thiếu telemetry hiển thị Unknown. Bộ đọc CSV của app kiểm tra lưới thời gian và có thể từ chối cả log nếu sai lưới. |

Các giá trị ngưỡng và thời gian nằm trong `OverrideThresholds`. Quy tắc phát hiện có chủ đích giới hạn ở can thiệp ngược chiều LKA. Một thao tác mạnh cùng chiều hệ thống, hoặc một thao tác khi không có lực giữ làn, có thể nằm ngoài phạm vi nhận biết này. [Mã bộ nhận biết](../vde/driver_override.py) · [Đường chạy UI](../script/app/simulation_online.py)

## Cơ sở tham khảo

Heesen và cộng sự thử nghiệm một thiết kế cho phép người lái giành lại quyền lái bằng tác động lái ngược vượt ngưỡng trong cửa sổ 0,3 s. Iwano và cộng sự ghi nhận trong simulator rằng người lái cũng có thể tác động ngược để hãm chuyển động do hệ thống tạo ra. Hai kết quả này là căn cứ để xét **chiều lực, cường độ và thời gian duy trì**, đồng thời giải thích vì sao một khoảng mô-men trái dấu chưa đủ để kết luận ý định. Các số 2,0 Nm, 0,6 Nm và 200 ms của M10 là thông số thiết kế cho bản thử hiện tại. [Heesen và cộng sự, IET Intelligent Transport Systems](https://ietresearch.onlinelibrary.wiley.com/doi/10.1049/iet-its.2013.0119) · [Iwano và cộng sự, IFAC 2014](https://skoge.folk.ntnu.no/prost/proceedings/ifac2014/media/files/1015.pdf)

## Demo và nhãn độc lập

Trong `driver_override`, hệ thống bám tâm làn. Người lái đổi đường mục tiêu sang trái 1,6 m từ giây 10 đến trước giây 13, rồi sang phải 1,6 m từ giây 21 đến trước giây 24. Sai lệch mục tiêu làm thay đổi động học thật của vòng mô phỏng qua khâu nhìn trước, trễ cánh tay và cột lái. Cột `override_ref` trong tệp sim-truth đánh dấu thời gian người lái yêu cầu đường mục tiêu lệch. Nhãn này độc lập với dấu và ngưỡng mô-men. App chỉ đọc nhãn sau khi hoàn tất ước lượng. Có kiểm thử xác nhận bỏ hoàn toàn tệp truth vẫn thu được cùng cờ từng mẫu. [Cấu hình](../script/sim/configs/driver_override.yaml) · [Lịch thao tác](../script/sim/configs/driver_override-disturbance.csv)

Chạy từ gốc repo bằng PowerShell. Lệnh đầu mở dịch vụ local; truy cập `http://127.0.0.1:8069/`. Các lệnh sau có thể chạy ở terminal khác.

```powershell
.\.venv\Scripts\python.exe -m script.app --override-demo --port 8069
.\.venv\Scripts\python.exe -m script.sim script/sim/configs/driver_override.yaml --out data/override-demo
.\.venv\Scripts\python.exe -m benchmarks.m9_override_study --out data/override-demo/results.csv
.\.venv\Scripts\python.exe -m pytest -q tests/test_driver_override.py tests/test_driver_ui.py
```

Ở bản gốc, trên đồ thị Override, đường vàng là cờ ước lượng và nét đứt là lịch đổi mục tiêu. Hai lần đầu chạm ON là **10,45 s** và **21,53 s**. Bốn đoạn cờ ON xuất hiện trong hai thao tác. Cờ có thể hạ khi lực tay yếu đi hoặc khi người lái tạm đánh lái cùng chiều LKA dù mục tiêu vẫn lệch.

## Kết quả bản gốc trước tối ưu

Bộ kiểm tra gồm bốn ca can thiệp hai chiều ở 60–85 km/h, bốn ca đối chứng ghép cặp cùng seed, tốc độ và trợ lực nhưng người lái bám tâm làn, cùng một ca `lane_keep` chuẩn có bật xuất kênh LKA. Đây là bộ kiểm tra chức năng mô phỏng.

| Chỉ tiêu | Kết quả |
|---|---|
| Phát hiện sự kiện | **8/8** khoảng có nhãn chứa ít nhất một mẫu ON. Đếm theo sự kiện có thể che khuất việc cờ bị ngắt giữa thao tác. |
| Độ trễ lần đầu | **450–540 ms**, trung vị **510 ms**, tính từ lệnh đổi mục tiêu tới mẫu ON đầu tiên trong cùng khoảng. |
| Bỏ sót theo thời gian | **1.203/2.400 mẫu (50,13%)** có nhãn can thiệp nhưng cờ báo OFF. |
| Báo nhầm theo thời gian | **194/27.209 mẫu (0,71%)** có nhãn không can thiệp nhưng cờ báo ON. Bốn ca đối chứng ghép cặp có 0 mẫu báo ON; riêng ca giữ làn chuẩn có một đợt báo nhầm dài **520 ms**. |
| Độ phủ | Có quyết định ở **29.600/29.609 mẫu**. Mỗi ca có một mẫu khởi động Unknown. Mẫu Unknown được báo riêng và vẫn nằm trong mẫu số thời gian có nhãn. |
| Demo 65 km/h | Phát hiện **2/2** sự kiện, bỏ sót **348/600** mẫu có nhãn, báo nhầm **28/2.601** mẫu ngoài nhãn. |

Khi chốt nghiệm thu cần xác định sản phẩm muốn báo **thời điểm bắt đầu chống lại giữ làn** hay duy trì **quyền lái trong suốt thao tác**. Với mục tiêu duy trì quyền, tỷ lệ bỏ sót theo thời gian và việc tách một sự kiện thành nhiều đoạn ON là các điểm cần xử lý. Mốc <1% và 200 ms đã dùng cho *hands-on* thuộc bộ chỉ tiêu hands-on của PRD. Nhóm phụ trách cần chọn riêng ngưỡng chấp nhận, độ trễ và cách xử lý can thiệp cùng chiều cho *override*. [Số liệu từng ca của bản gốc](../benchmarks/m9_override_baseline.csv) · [Mã tái lập](../benchmarks/m9_override_study.py) · [PRD](VDE-PRD-ENG.md)

## Kiểm tra riêng hands-on trên demo override

Chạy lại các CSV mặc định do UI `--override-demo` phục vụ, với bộ phân loại M9 M10 100 Hz ở cấu hình mặc định. Lịch mô phỏng chỉ có một lần đặt tay ở giây 2, sau đó giữ liên tục đến hết giây 32. Bộ nhận biết lên ON lần đầu ở 2,10 s, rồi rơi xuống OFF **12 lần**. Đợt dài nhất gồm 75 mẫu từ 10,73 đến 11,47 s. Từ giây 3, độ bám tay mô phỏng luôn lớn hơn 0,9999.

| Khoảng đối chiếu | Số mẫu báo sai | Tỷ lệ |
|---|---:|---:|
| Lịch tay OFF, dự đoán ON | 0/200 | 0% |
| Lịch tay ON, dự đoán OFF | 300/3.001 | 10,00% |
| Lịch tay ON trong hai khoảng can thiệp, dự đoán OFF | 162/600 | 27,00% |
| Lịch tay ON ngoài hai khoảng can thiệp, dự đoán OFF | 138/2.401 | 5,75% |

Một mẫu khởi động Unknown ở giây 0. Các số trên chấm trạng thái tay. Tỷ lệ bỏ sót override 50,13% ở bảng tổng hợp chấm một đầu ra khác trên chín kịch bản. Khi tinh chỉnh, cần kiểm tra khả năng giữ ON ở ca này cùng độ trễ nhận ra nhả tay thật ở các ca có nhả tay.

### Đối chứng bản gốc với thông tin tiếp xúc lý tưởng

Trên riêng demo 65 km/h, phát lại cùng mô-men tay và mô-men LKA qua `DriverOverrideDetector` với cùng ngưỡng. Trong phép đối chứng ngoại tuyến, thay cờ tay bằng `hands_on_ref` tại các mẫu đã có quyết định tay, giữ nguyên mẫu khởi động Unknown. Cách này cô lập ảnh hưởng của đầu vào hands-on. Đây là nhãn mô phỏng lý tưởng, chưa đo cảm biến tiếp xúc thật.

| Đầu vào tay | Bỏ sót trong 600 mẫu có thao tác | Báo ON ngoài thao tác (2.601 mẫu) | Các đoạn ON | Lần đầu ON trong mỗi thao tác |
|---|---:|---:|---:|---|
| Cờ ước lượng mặc định | 348 (58,0%) | 28 (1,08%) | 4 | 10,45 s và 21,53 s |
| Nhãn tiếp xúc lý tưởng | 302 (50,3%) | 54 (2,08%) | 4 | 10,45 s và 21,53 s |

Phần tăng 26 mẫu ON ngoài lịch nằm ở đuôi thao tác thứ nhất. Cả hai cấu hình vẫn tách mỗi thao tác thành hai đoạn ON. Khi thử đổi logic duy trì, cần chấm đồng thời các khoảng ngắt giữa thao tác và độ trễ tắt sau thao tác.
