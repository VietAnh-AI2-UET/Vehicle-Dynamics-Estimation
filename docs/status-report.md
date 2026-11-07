# Status report: Vehicle Dynamics Estimation

**Ngày:** Fri 6 Nov 2026 | **PRD:** 0.5 (draft) | **Roadmap:** line 5 và Section 7 đều ghi PRD 0.5, khớp.

Trong báo cáo này, `me` là bạn (người đọc), `mentor` là mentor. Báo cáo chỉ đọc và kiểm tra, không sửa file nào khác.

---

## 1. Tiến độ ba change request

| # | Request | Trạng thái | Đã đổi | Cách kiểm tra |
| --- | --- | --- | --- | --- |
| 1 | Tab (a) split: `m`, `lf`, `lr` là measured upload bắt buộc; bảng 8 dòng; "Measured, not scored" | **Done** | Sidebar A có group Measured parameters, bỏ `#use-priors`, thêm legend Measured; PRD, roadmap, `understand-task.md` cập nhật | Chromium: bảng đúng trước Run, sau Run, sau Reset; có screenshot. Script: mọi ID trong UI và roadmap đều có trong PRD |
| 2 | AC mới cho thiếu required row; steering ratio thành measured bắt buộc | **Done** | AC-15, FR-A6 (P1), R15; UI: Steering ratio là dòng `measured`; M12 "Done when" và Section 5 của roadmap | Chromium: Steering ratio hiện "from file" và "Measured, not scored". AC-15 mới có trên giấy, xem A15 |
| 3 | Part (c) adapt `Cf/m`, `Cr/m` thay cho `Cf`, `Cr`, `m` | **Done** theo đúng phạm vi yêu cầu | Tab (c) đổi plot và bảng; Sidebar O đổi hint và note; decision block trong PRD Section 5 (c); AC-06, AC-07, R16, R17; ví dụ (c) trong `understand-task.md` | Chromium: plot, bảng, note đúng. Tính lại `K_us` = 2.10 và 2.82 °/g, khớp ví dụ 2.1 và 2.8. Mermaid: parse OK cả 3 diagram. AC-06 và AC-07 chưa chấm được, xem A1, A2 |

**Kiểm tra UI hôm nay (trên bản copy, không sửa file):**

| Mục | Kết quả |
| --- | --- |
| Focus outline bằng phím Tab thật | File input và nút Export: thấy rõ. Nút Run: không thấy, xem C1 |
| Tab order | Có 3 điểm dừng vô hình trên tab (a), xem C1 |
| Chọn file qua CDP `setFileInputFiles` | Closed-loop đổi từ "Not run" sang "Pass / Fail / No reference". Hộp thoại chọn file thật vẫn chưa thử |
| Cột Status ở 500 px | Bị che ở tab (a) (635/443 px) và (d) (606/443 px), phải cuộn ngang. Tab (b), (c) vừa đủ, xem C2 |
| Không tràn ngang toàn trang | OK ở 1400, 859, 700, 500, 320 px (320 px bằng device emulation) |
| Firefox 158 | Tab (a) render đúng. Click và `:has(input:valid)` chưa thử trên Firefox |
| Mermaid | Mới parse, chưa xem hình render |

---

## 2. Open issues cần quyết định

### A. Chặn development hoặc acceptance

CSV format freeze vào **Tue 10 Nov**, nên A1, A3, A4, A6 cần chốt trước ngày đó vì đều đổi PRD 4.4.

**A1. Reference của (c) không biểu diễn được giá trị đổi theo thời gian**
- **Issue:** PRD 4.4 chỉ cho Reference parameters một giá trị mỗi tham số và Reference signals không có cột tỉ số, trong khi AC-06 (48.5 → 43.6) và AC-07 đổi giữa run.
- **Why it matters:** AC-06, AC-07 không chấm được, và đường Reference trên plot (c) không có dữ liệu. Với Pacejka, "true" `Cf` cũng chưa được định nghĩa.
- **Options:** (1) Thêm `Cf_m_ref`, `Cr_m_ref`, `K_us_ref` vào Reference signals; (2) Reference parameters theo từng đoạn thời gian; (3) chỉ chấm giá trị cuối sau fault.
- **Your recommendation:** (1), vì khớp cơ chế join trên `t` sẵn có. Simulator tính giá trị true bằng cách tuyến tính hoá Pacejka tại tải hiện tại.
- **Who decides:** me

**A2. AC-06 và AC-07 có thể pass mà estimator gần như không adapt**
- **Issue:** Với AC-06, chỉ cần nhích từ 48.5 xuống 48.0 đã đạt ≤ 10% so với 43.6; với AC-07, theo chính ví dụ +18% trong PRD thì tỉ số không đổi nên estimator đứng yên vẫn pass.
- **Why it matters:** Hai AC chính của (c) không chứng minh được khả năng adapt.
- **Options:** (1) Thêm tiêu chí phải bắt được ít nhất 80% mức thay đổi thật; (2) quy định load change scenario sao cho tỉ số thật đổi trên 10%; (3) siết target xuống ≤ 5%.
- **Your recommendation:** (1) và (2), giữ nguyên target 10% của bạn.
- **Who decides:** me

**A3. `δ` chưa được định nghĩa**
- **Issue:** PRD 4.4 và `understand-task.md` chỉ ghi "steering angle", còn FR-A6 dùng `δ_steering_wheel`; ví dụ `δ=28°` chỉ hợp lý nếu là góc vô lăng.
- **Why it matters:** Simulator, M1 và (b) có thể hiểu khác nhau, gây sai lệch cỡ steering ratio (15.5 lần).
- **Options:** (1) `δ` là góc vô lăng; (2) `δ` là góc bánh xe.
- **Your recommendation:** (1), vì production log đo góc vô lăng và steering ratio đã là input bắt buộc.
- **Who decides:** me

**A4. `T_EPS`, `T_aligning` không có đường đi hợp lệ cho (e) online**
- **Issue:** Production log trong PRD 4.4 không có `T_EPS`, NFR "Existing sensors only" không liệt kê nó, FR-E3 (P0) lại cần `T_aligning` trong khi FR-D4 là P1, và roadmap Week 3 cho B dùng giá trị plant.
- **Why it matters:** AC-09 và M9 chưa có input chính thức; dùng giá trị plant đồng nghĩa estimator đọc dữ liệu true.
- **Options:** (1) Thêm `T_EPS` vào online log (tín hiệu ECU), M9 tự tính `T_aligning`, FR-D4 lên P0; (2) giữ giá trị plant cho prototype và ghi rõ giới hạn; (3) dùng `T_req` qua EPS model từ (d).
- **Your recommendation:** (1), đồng thời thêm `T_EPS_ref`, `T_aligning_ref` để chấm. Tốn thêm việc cho Week 3 của A và B.
- **Who decides:** me

**A5. Tham số roll của estimator không có nguồn**
- **Issue:** PRD 4.1 và 4.3 dùng model "bicycle + roll" cho estimator, nhưng roll inertia, roll stiffness, chiều cao CoG không có trong measured file, nominal output hay reference, và chưa có dạng tỉ số.
- **Why it matters:** M3 Week 2 không có số để chạy, và đây là chỗ có thể vẫn cần `m` tuyệt đối online.
- **Options:** (1) Bỏ roll khỏi estimator, chỉ giữ trong plant; (2) thêm dòng vào measured file; (3) identify từ log.
- **Your recommendation:** (1), giữ bank làm state; plant khác estimator còn phục vụ R3. B xác nhận trong observability analysis Week 1.
- **Who decides:** me

**A6. File Nominal set (override) không quy định dòng nào**
- **Issue:** PRD 4.4 chỉ ghi `parameter, value`, trong khi online cần `Cf0/m`, `Cr0/m`, `Iz/m`, `lf`, `lr`, steering ratio và `m` cho `T_aligning`.
- **Why it matters:** Sidebar O không kiểm tra được override file, và AC-15 không áp dụng cho nó.
- **Options:** (1) Cùng dòng với Export nominal set (`m`, `Iz`, `lf`, `lr`, `Cf0`, `Cr0`, `steering_ratio`), thiếu thì block; (2) cho nhập trực tiếp các tỉ số.
- **Your recommendation:** (1), một định dạng duy nhất cho cả export và override.
- **Who decides:** me

**A7. σ là P1 nhưng AC-06 cần σ**
- **Issue:** FR-C5 là P1 và roadmap xếp "σ output" vào Week 4, trong khi AC-06 yêu cầu "σ decreases" và phải pass ở Week 3; plot (c) cũng vẽ σ.
- **Why it matters:** AC-06 không thể pass đúng hạn theo kế hoạch hiện tại.
- **Options:** (1) Nâng FR-C5 lên P0; (2) bỏ σ khỏi AC-06.
- **Your recommendation:** (1), RLS đã có sẵn covariance nên việc thêm rất ít.
- **Who decides:** me

**A8. `K_us` trong AC-07 không có target ở (c)**
- **Issue:** AC-07 ghi "`K_us` stays within its target" nhưng Section 3 chỉ có target của (a), và bảng tab (c) không có dòng `K_us`.
- **Why it matters:** Không biết so `K_us` với giá trị nào, và UI không có chỗ hiện Pass/Fail.
- **Options:** (1) Thêm metric Slow (c) `K_us` ≤ 10% so với `K_us` true hiện tại và thêm dòng vào bảng (c); (2) bỏ `K_us` khỏi AC-07.
- **Your recommendation:** (1), vì `K_us` vẫn là output của (c).
- **Who decides:** me

**A9. AC-09 không dùng target của Section 3**
- **Issue:** Section 3 có delay ≤ 200 ms và false rate < 1%, còn AC-09 chỉ ghi "no significant false positives" và không nhắc delay.
- **Why it matters:** Hai metric của (e) không được test nào kiểm tra.
- **Options:** (1) Ghi hai target vào AC-09; (2) tách AC mới.
- **Your recommendation:** (1), chỉ sửa một dòng.
- **Who decides:** me

**A10. Một số output P0 của (b) không có target và AC**
- **Issue:** `vy` (FR-B1), grade (FR-B2), bias `a_x`, `a_y` (FR-B3) có plot ở tab (b) nhưng không có metric trong Section 3 và không có AC.
- **Why it matters:** Không có tiêu chí pass, và Status của chúng không tồn tại trong bảng (b).
- **Options:** (1) Thêm target đề xuất và mở rộng AC-02, AC-04; (2) ghi rõ "report only".
- **Your recommendation:** (1) cho grade và bias, (2) cho `vy` vì nó đi theo `β`. Gửi số đề xuất cùng câu hỏi thresholds (Q1).
- **Who decides:** me

**A11. Target của (d) không khớp giữa các nơi**
- **Issue:** AC-08 và UI có friction ≤ 10% nhưng Section 3 không có; rate limit (FR-D3, P0), column inertia, torsion stiffness ghi "To be set" trong UI và không có AC; PRD 4.5.5 cũng không liệt kê hai dòng cuối.
- **Why it matters:** Rate limit là P0 nhưng không chấm được.
- **Options:** (1) Thêm friction và rate limit ≤ 10% vào Section 3 và AC-08, hai dòng còn lại là report only; (2) đặt target cho cả năm.
- **Your recommendation:** (1).
- **Who decides:** me

**A12. AC-05 và AC-10 không có tiêu chí số**
- **Issue:** Drift "≈ 0" của AC-05 không có dung sai, còn AC-10 "runs stably and reproduces interaction" không có metric và controller stub chưa được định nghĩa.
- **Why it matters:** Người chấm có thể kết luận khác nhau.
- **Options:** (1) AC-05 đổi tối đa 0.1% trong 60 s; AC-10 giới hạn `lateral_offset` và không phân kỳ; (2) giữ định tính, chứng minh bằng plot.
- **Your recommendation:** (1), đây là số đề xuất, cần chốt cùng Q1.
- **Who decides:** me

**A13. Không có test cho trường hợp `Iz` đổi trạng thái**
- **Issue:** FR-A5 cho `Iz` là measured hoặc estimated, nhưng không AC nào kiểm tra việc chuyển đổi; mock cũng chỉ hiện `Iz` ở trạng thái estimated kèm note.
- **Why it matters:** Hành vi P0 này không được nghiệm thu.
- **Options:** (1) Mở rộng AC-15 với hai trường hợp có và không có `Iz`; (2) thêm AC-16.
- **Your recommendation:** (2), vì AC-15 là test cho lỗi, còn đây là hành vi đúng.
- **Who decides:** me

**A14. FR-A6 chưa thực hiện được**
- **Issue:** FR-A6 cần low-speed circle nhưng FR-S3 và Sidebar A chỉ có một circle ISO 4138, tolerance chưa có số, UI không có chỗ hiện warning, và không có AC.
- **Why it matters:** Task P1 của A trong Week 4 không có dữ liệu để chạy.
- **Options:** (1) Thêm scenario, input tuỳ chọn và warning; (2) chỉ chạy khi circle log có đoạn tốc độ thấp; (3) bỏ FR-A6.
- **Your recommendation:** (2), ít việc nhất và không thêm input. Có thể đề xuất tolerance 5%.
- **Who decides:** me

**A15. Trạng thái lỗi của AC-14, AC-15 chưa có thiết kế**
- **Issue:** Mock chỉ mô tả lỗi trong `.note`, và Run vẫn chạy khi chưa có file nào; không có vị trí hiện lỗi tên dòng thiếu hay warning `_ref`.
- **Why it matters:** A phải tự quyết định UI này khi làm Dash, và AC-15 yêu cầu lỗi phải nêu tên dòng.
- **Options:** (1) Thêm vùng lỗi tĩnh vào mock; (2) dùng `:has(input:invalid)` để khoá Run khi thiếu file; (3) để đến khi làm Dash.
- **Your recommendation:** (1), cần ít nhất một vị trí đã thống nhất. (2) không kiểm tra được nội dung file nên không thay thế được.
- **Who decides:** me

**A16. R16, R17 chưa có người làm, và R17 chỉ nói một chiều**
- **Issue:** Mitigation ghi "report the effect in a load change scenario" nhưng roadmap không có task; R17 chỉ nhắc tải xa CoG, trong khi tải gần CoG cũng làm sai: +300 kg cách CoG 0.5 m khiến `Iz/m` giảm khoảng 13%.
- **Why it matters:** Scenario hành khách của AC-07 sẽ gặp đúng sai số này, và có thể fail mà không rõ nguyên nhân.
- **Options:** (1) Sửa R17 và thêm task cho B ở Week 3; (2) chỉ sửa câu chữ; (3) thêm scenario tải lệch riêng.
- **Your recommendation:** (1), gộp vào task AC-07 sẵn có.
- **Who decides:** me

**A17. CSV freeze diễn ra trước khi mentor trả lời**
- **Issue:** Freeze là Tue 10 Nov, câu hỏi gửi Mon 9 Nov, hạn chờ trả lời là Mon 16 Nov; M1 ghi "Mentor questions sent" vào Fri 13 Nov; roadmap Section 6 không có phương án nếu mentor từ chối measured inputs hoặc ratio adaptation.
- **Why it matters:** Một câu trả lời "không" sẽ làm đổi file format, tab (a), tab (c) và các AC sau khi đã freeze.
- **Options:** (1) Freeze theo thiết kế hiện tại và cho phép một lần đổi sau khi có trả lời; (2) hoãn freeze; (3) hỏi mentor trực tiếp ngay Mon 9 Nov hai câu Q5, Q6.
- **Your recommendation:** (3) và (1): hai câu này ảnh hưởng thiết kế nên cần trả lời sớm nhất.
- **Who decides:** me

### B. Nhất quán tài liệu

**B1. `docs/nominal-params-type.xlsx` không còn khớp measured file**
- **Issue:** Sheet `Tham số (a)` và `CSV mẫu` vẫn ghi steering ratio là tuỳ chọn; `CSV mẫu` vẫn bắt buộc `L` và có kiểm tra `lf + lr = L`; tiêu đề vẫn là "Reference parameters"; bảng đếm vẫn là nhóm đo = 3.
- **Why it matters:** Ai xuất CSV từ mẫu này sẽ có dòng `L` thừa, và có thể thiếu `steering_ratio` nên bị AC-15 chặn.
- **Options:** (1) Cập nhật hai sheet đầu, giữ sheet `Ví dụ lf lr` vì `L` chỉ dùng để tính `lf`, `lr`; (2) xoá file; (3) chuyển mẫu thành CSV trong repo.
- **Your recommendation:** (1), kèm đổi tiêu đề thành "Measured parameters". PRD không quy định tên file nên không cần đổi tên `.xlsx`.
- **Who decides:** me

**B2. Một số câu vẫn nói toàn bộ nominal set lấy từ track test**
- **Issue:** US-01, PRD 1.2, `understand-task.md` (bảng "3 groups", work item (a), flowchart O2).
- **Why it matters:** Người đọc thấy khác với FR-A3 và FR-A5.
- **Options:** (1) Sửa tất cả; (2) sửa PRD và bảng, giữ work item (a) vì đó là lời của brief.
- **Your recommendation:** (2), và làm sau khi có trả lời Q6.
- **Who decides:** me

**B3. Định nghĩa slow parameters còn nhắc CoG**
- **Issue:** `understand-task.md` ghi slow parameters mô tả "current center of gravity", trong khi `lf`, `lr` được giữ ở nominal.
- **Why it matters:** Mâu thuẫn trực tiếp với decision của (c).
- **Options:** (1) Bỏ cụm này; (2) ghi CoG không được ước lượng online.
- **Your recommendation:** (2), nêu rõ giới hạn.
- **Who decides:** me

**B4. Câu chữ FR-U2, FR-U3, M12 chưa theo kịp**
- **Issue:** FR-U3 chỉ liệt kê Pass / Fail / No reference, chưa có "Measured, not scored"; FR-U2 và M12 trong PRD 4.2 chỉ nói kiểm tra cột, chưa nói kiểm tra dòng.
- **Why it matters:** Khác với FR-A5, AC-15 và roadmap.
- **Options:** (1) Sửa ba dòng; (2) để FR-A5 bao phủ.
- **Your recommendation:** (1), chỉ mất vài từ.
- **Who decides:** me

**B5. Số trong ví dụ UC-01 không nhất quán**
- **Issue:** Với `δ=28°`, `a_y=2.0`, `v=14`, ratio 15.5, một điểm cho khoảng 1.1 °/g thay vì 2.1; ngoài ra `v·r` = 2.2 trong khi `a_y` = 2.0 (cũng có trong `understand-task.md` (a)).
- **Why it matters:** Ai dùng ví dụ này làm unit test sẽ fail; đúng ra `K_us` cũng là độ dốc qua nhiều điểm chứ không phải một điểm.
- **Options:** (1) Sửa số; (2) ghi "minh hoạ, không dùng để test".
- **Your recommendation:** (1), để ví dụ dùng được làm test.
- **Who decides:** me

### C. Cosmetic và UI

**C1. Keyboard trên mock**
- **Issue:** Trên tab (a), Tab dừng ở các radio ẩn `run-d-idle`, `run-o-idle`, `e-online` mà không hiện gì; outline teal của nút Run nằm trên nền teal nên không thấy; muốn tới Run phải dùng phím mũi tên từ Reset.
- **Why it matters:** Người dùng bàn phím không biết mình đang ở đâu.
- **Options:** (1) Sửa bằng CSS: đổi màu outline của `.btn-run`, ẩn radio không thuộc tab đang mở; (2) chỉ đổi màu outline; (3) để đến khi làm Dash.
- **Your recommendation:** (2) nếu mock chỉ dùng để thống nhất màn hình, vì Dash sẽ dùng button thật; (1) nếu còn demo mock bằng bàn phím.
- **Who decides:** me

**C2. Cột Status bị che ở 500 px**
- **Issue:** Tab (a) và (d) cần cuộn ngang trong bảng để thấy Status.
- **Why it matters:** Status là cột quan trọng nhất, nhưng công cụ này chạy trên máy tính nên hiếm khi gặp.
- **Options:** (1) Giữ nguyên; (2) ghim cột Status; (3) ẩn cột Reference ở màn hình hẹp.
- **Your recommendation:** (1).
- **Who decides:** me

**C3. Câu chữ nhỏ**
- **Issue:** Hint Sidebar A dùng "True values" trong khi tên chung là Reference; `priors` ở R1 và roadmap Section 6 dễ nhầm với option đã bỏ; header PRD ghi Python/MATLAB còn 4.3 đề xuất Python.
- **Why it matters:** Không ảnh hưởng chức năng.
- **Options:** (1) Sửa cùng đợt tới; (2) bỏ qua.
- **Your recommendation:** (1).
- **Who decides:** me

### D. Câu hỏi cho mentor

**Đã có trong roadmap Week 1 Shared với hạn Mon 9 Nov:** Q1, Q2, Q3, Q4, Q5. **Chưa có:** Q6.

| ID | Câu hỏi | Trong list Mon 9 Nov? |
| --- | --- | --- |
| Q1 | Ai chốt threshold của Section 3? | Có ("metric thresholds") |
| Q2 | Có real log kèm reference không? | Có |
| Q3 | Target ECU và compute budget? | Có |
| Q4 | Hands-on threshold mặc định? | Có |
| Q5 | Ratio adaptation có chấp nhận được không, vì brief ghi "adapt mass"? | Có |
| Q6 | `m`, `lf`, `lr`, steering ratio là measured input có được không? | **Không.** Chỉ có task Week 1 "reviewed with the mentor", không có ngày trước Fri 13 Nov |

**Q1. Thresholds**
- **Issue:** PRD Section 3 chỉ là "initial proposals", kể cả các số đề xuất ở A10, A11, A12.
- **Why it matters:** Mọi Pass/Fail đều phụ thuộc vào các số này.
- **Options:** (1) Mentor chốt; (2) dùng số trong PRD và ghi rõ trong report.
- **Your recommendation:** Gửi kèm số đề xuất; không có trả lời trước Mon 16 Nov thì dùng (2), đúng như roadmap Section 6.
- **Who decides:** mentor

**Q2. Real logs**
- **Issue:** PRD open questions, R3, R9: chưa biết có log thật với reference không.
- **Why it matters:** Nếu không có, R3 chỉ được giảm bằng plant phi tuyến.
- **Options:** (1) Có log thật; (2) chỉ dữ liệu tổng hợp.
- **Your recommendation:** Lập kế hoạch theo (2).
- **Who decides:** mentor

**Q3. ECU budget**
- **Issue:** Metric "≤ 1 ms on target hardware (to be fixed later)" chưa có phần cứng, và AC-11 chỉ yêu cầu báo cáo compute time.
- **Why it matters:** AC-11 không có ngưỡng pass thật sự.
- **Options:** (1) Mentor cho ECU và budget; (2) đo trên laptop và báo cáo, không kết luận pass.
- **Your recommendation:** (2) nếu chưa có trả lời, và ghi rõ trong report.
- **Who decides:** mentor

**Q4. Hands-on threshold**
- **Issue:** PRD không có default và các ô Hands-on, Hysteresis trên UI đang trống.
- **Why it matters:** AC-09 và M9 cần một số; ví dụ `0.60 Nm` → YES chỉ cho biết threshold < 0.6.
- **Options:** (1) Mentor cho số; (2) tự đề xuất rồi tune trên scenario false rate.
- **Your recommendation:** Hỏi kèm đề xuất theo (2).
- **Who decides:** mentor

**Q5. Ratio adaptation**
- **Issue:** Brief ghi "adapt mass", còn PRD 0.5 không ước lượng `m` online.
- **Why it matters:** Nếu bị từ chối, tab (c), AC-05, AC-06, AC-07 và M6 đều phải đổi.
- **Options:** (1) Chấp nhận tỉ số; (2) yêu cầu `m` và cần thêm nguồn thông tin; (3) tỉ số là chính, `m` chỉ là chỉ báo định tính.
- **Your recommendation:** (1), kèm lý do quan sát được trong PRD.
- **Who decides:** mentor

**Q6. Measured inputs**
- **Issue:** Brief ghi nominal set được identify từ manoeuvre, còn PRD đo `m`, `lf`, `lr`, steering ratio; câu hỏi này có trong PRD open questions nhưng thiếu trong list Mon 9 Nov của roadmap.
- **Why it matters:** Nếu bị từ chối, FR-A3, FR-A5, AC-01, AC-15 và tab (a) phải đổi, sau khi CSV đã freeze.
- **Options:** (1) Thêm vào list Mon 9 Nov; (2) giữ ở buổi review Week 1.
- **Your recommendation:** (1).
- **Who decides:** me thêm vào list, mentor trả lời

---

## 3. Đối chiếu theo yêu cầu

### Chỗ còn dùng `Cf`, `Cr`, `m` tuyệt đối online

| Phần | Vị trí | Đánh giá |
| --- | --- | --- |
| (b) | M3, roll model trong PRD 4.1, 4.3 | Chưa rõ, xem A5. Phần bicycle đã ở dạng tỉ số trong 4.3 |
| (c) | Reference parameters trong 4.4 | Chủ ý, chỉ dùng để chấm. Thiếu tỉ số theo thời gian, xem A1 |
| (e) | `T_aligning` trong UC-05, FR-D4, FR-E3 | Chủ ý, dùng nominal `m` (R16). Input chưa rõ, xem A4 |
| Start values | Override file | Cần `m` để tính tỉ số, xem A6 |
| Simulator | FR-S2 (`Cf` drift, `m` change) | Đúng, đây là tham số plant. Thiếu output tỉ số, xem A1 |
| ACs | AC-06 mô tả fault bằng `Cf`, rồi đổi sang `Cf/m` | Đúng. AC-05, AC-07 đã dùng tỉ số |
| Mô tả vật lý | PRD 1.1, glossary trong `understand-task.md` | Đúng, không cần đổi |

### Section 3 so với AC

| Metric | Target | AC | Khớp? |
| --- | --- | --- | --- |
| `m`, `lf`, `lr`, steering ratio | Not applicable | AC-01, AC-15 | Có |
| `Iz` khi estimated | ≤ 5% | AC-01 | Có, thiếu test chuyển trạng thái (A13) |
| `Cf0`, `Cr0`, `K_us` | ≤ 10% | AC-01 | Có |
| `β` RMSE | ≤ 0.3° | AC-02 | Có |
| Bank | ≤ 0.5° | AC-03 | Có |
| `r` bias | ≤ 0.1 °/s | AC-04 | Có, AC-04 ghi "correctly" nên nên dẫn số |
| `Cf/m`, `Cr/m` | ≤ 10% | AC-06, AC-07 | Chưa (A1, A2) |
| Convergence | ≤ 10 s | AC-06 | Có |
| Drift | ≈ 0 | AC-05 | Thiếu dung sai (A12) |
| Latency, bandwidth | ≤ 10% | AC-08 | Có, friction lệch (A11) |
| Predicted angle | ≤ 5% | AC-08 | AC-08 chỉ ghi "reproduces" (A11) |
| Hands-on delay, false rate | ≤ 200 ms, < 1% | AC-09 | Không (A9) |
| Compute time | ≤ 1 ms | AC-11 | Không có ngưỡng thật (Q3) |
| Deliverable | 100% | AC-13 | Có |

AC không gắn metric: AC-12, AC-14, AC-15 là test chức năng và có cách kiểm tra rõ; AC-10 thiếu tiêu chí (A12).

---

## Waiting on me

- **Trước Tue 10 Nov (đổi CSV format):** A1, A3, A4, A6.
- **Trước Mon 9 Nov:** thêm Q6 vào list câu hỏi mentor; chốt cách xử lý A17.
- **Trong Week 1:** A2, A5, A7, A8, A9, A10, A11, A12, A13, A14, A15, A16.
- **Khi rảnh, gộp một đợt:** B1, B3, B4, B5, C1, C2, C3. B2 làm sau khi có trả lời Q6.

## Waiting on mentor

- **Ảnh hưởng thiết kế, cần sớm nhất:** Q5 ratio adaptation, Q6 measured inputs.
- **Tiêu chí acceptance:** Q1 thresholds, Q3 ECU budget, Q4 hands-on threshold.
- **Dữ liệu:** Q2 real logs.
