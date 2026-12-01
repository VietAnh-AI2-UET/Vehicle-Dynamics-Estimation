# Tài liệu tham khảo cho các mô-đun

Các phương pháp dùng trong ba mô-đun (a) Nominal, (d) EPS và M10 Simulator, kèm paper gốc.

Ký hiệu:
- ✅ đã tra web, khớp DOI hoặc mã SAE.
- ⚠️ chưa tìm thấy DOI, hoặc chỉ thấy trong danh mục tham khảo của bài khác. Cần kiểm tra lại trước khi trích dẫn.

## (a) Nominal estimation — `script/estimators/nominal/`

**Ý tưởng:** từ bài chạy vòng tròn, đo xem xe cần thêm bao nhiêu góc lái khi cua gắt hơn. Kết quả là hệ số thiếu lái `K_us`. Từ bài đánh lái bậc và bài quét sin, thử lần lượt các giá trị độ bám lốp và quán tính quay cho đến khi mô hình xe đạp khớp với số đo. Kết quả là `Cf0`, `Cr0` và `Iz`.

| Phương pháp | Tài liệu | Trạng thái |
|---|---|---|
| Bài thử chạy vòng tròn ổn định | ISO 4138, *Passenger cars — Steady-state circular driving behaviour — Open-loop test methods* | tiêu chuẩn |
| Bài thử đánh lái bậc / quét sin | ISO 7401, *Road vehicles — Lateral transient response test methods — Open-loop test methods* | tiêu chuẩn |
| Mô hình xe đạp (bài gốc) | P. Riekert, T. E. Schunck, "Zur Fahrmechanik des gummibereiften Kraftfahrzeugs", *Ingenieur-Archiv* 11, 210–224, 1940 | ⚠️ |
| Mô hình xe đạp (sách) | R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012 | ⚠️ |
| Hệ số thiếu lái | T. D. Gillespie, *Fundamentals of Vehicle Dynamics*, SAE, 1992 | ⚠️ |
| Ước lượng độ bám lốp từ dữ liệu lái | C. Sierra, E. Tseng, A. Jain, H. Peng, "Cornering stiffness estimation based on vehicle lateral dynamics", *Vehicle System Dynamics* 44(sup1), 24–38, 2006. DOI [10.1080/00423110600867259](https://doi.org/10.1080/00423110600867259) | ✅ |
| Ước lượng độ bám lốp từ dữ liệu lái | C. Lundquist, T. B. Schön, "Recursive identification of cornering stiffness parameters for an enhanced single track model", 15th IFAC SYSID, 2009. DOI [10.3182/20090706-3-FR-2004.00287](https://doi.org/10.3182/20090706-3-FR-2004.00287) · [PDF](https://people.isy.liu.se/rt/schon/Publications/LundquistS2009.pdf) | ✅ |
| Ước lượng độ bám lốp từ dữ liệu lái | M. C. Best, T. J. Gordon, P. J. Dixon, "An extended adaptive Kalman filter for real-time state estimation of vehicle handling dynamics", *Vehicle System Dynamics* 34(1), 57–75, 2000. DOI [10.1076/0042-3114(200008)34:1;1-K;FT057](https://doi.org/10.1076/0042-3114(200008)34:1;1-K;FT057) · [PDF](https://dspace.lboro.ac.uk/2134/8313) | ✅ |
| Khớp mô hình với dữ liệu (bình phương tối thiểu) | L. Ljung, *System Identification: Theory for the User*, 2nd ed., Prentice Hall, 1999 | ⚠️ |

Ghi chú: bài của Lundquist & Schön và bài của Best et al. ước lượng **trong lúc xe chạy**. Mô-đun (a) thì ước lượng **một lần, sau khi đã có log**. Hai bài này gần với mô-đun (c) hơn, nhưng vẫn dùng cùng mô hình xe đạp và cùng cách khớp dữ liệu.

## (d) EPS estimation — `script/estimators/EPS/`

**Ý tưởng:** coi trục lái là một khối quay, có quán tính, giảm chấn, lò xo thanh xoắn, ma sát khô và độ trễ tín hiệu. Thử lần lượt các giá trị cho đến khi góc vô-lăng mô phỏng khớp với góc đo trên mọi log. Băng thông đọc từ bài quét sin, tại điểm biên độ phản hồi giảm 3 dB. Tốc độ lái tối đa đọc từ log.

| Phương pháp | Tài liệu | Trạng thái |
|---|---|---|
| Mô hình EPS (motor, thanh xoắn, cảm giác lái) | A. Badawy, J. Zuraski, F. Bolourchi, A. Chandy, "Modeling and analysis of an electric power steering system", SAE 1999-01-0399, 1999. DOI [10.4271/1999-01-0399](https://doi.org/10.4271/1999-01-0399) | ✅ |
| Mô hình EPS và dao động của thanh xoắn | A. T. Zaremba, M. K. Liubakka, R. M. Stuntz, "Control and steering feel issues in the design of an electric power steering system", Proc. American Control Conference, 1998 | ⚠️ |
| Ảnh hưởng của thanh xoắn và ma sát lên cảm giác lái | P. E. Pfeffer, M. Harrer, D. N. Johnston, "Interaction of vehicle and steering system regarding on-centre handling", *Vehicle System Dynamics* 46(5), 413–428, 2008. DOI [10.1080/00423110701416519](https://doi.org/10.1080/00423110701416519) | ✅ |
| Sách tổng hợp về hệ thống lái | M. Harrer, P. Pfeffer (eds.), *Steering Handbook*, Springer, 2017 | ⚠️ |
| Mô hình ma sát (Coulomb, LuGre) | H. Olsson, K. J. Åström, C. Canudas de Wit, M. Gäfvert, P. Lischinsky, "Friction models and friction compensation", *European Journal of Control* 4(3), 1998. DOI [10.1016/S0947-3580(98)70113-X](https://doi.org/10.1016/S0947-3580(98)70113-X) | ✅ |

## M10 Simulator — `script/sim/`

**Ý tưởng:** mô hình xe đạp có thêm lắc ngang và độ nghiêng mặt đường. Lực lốp tính bằng Pacejka Magic Formula. Ở bài vòng hở, robot lái xe. Ở bài `lane_keep`, một người lái mô phỏng nhìn hai điểm phía trước rồi dùng cánh tay kéo vô-lăng, trên trục lái hai khối.

| Phương pháp | Tài liệu | Trạng thái |
|---|---|---|
| Lốp Magic Formula (bài đầu tiên) | E. Bakker, L. Nyborg, H. B. Pacejka, "Tyre modelling for use in vehicle dynamics studies", SAE 870421, 1987. DOI [10.4271/870421](https://doi.org/10.4271/870421) | ✅ |
| Lốp Magic Formula | H. B. Pacejka, E. Bakker, "The Magic Formula tyre model", *Vehicle System Dynamics* 21(sup1), 1992. DOI [10.1080/00423119208969994](https://doi.org/10.1080/00423119208969994) | ✅ (DOI khớp, chưa kiểm tra số tập) |
| Lốp (sách) | H. B. Pacejka, *Tire and Vehicle Dynamics*, 3rd ed., Butterworth-Heinemann, 2012. ISBN 978-0-08-097016-5 | ✅ |
| Người lái nhìn hai điểm (gần, xa) | D. D. Salvucci, R. Gray, "A two-point visual control model of steering", *Perception* 33(10), 1233–1248, 2004. DOI [10.1068/p5343](https://doi.org/10.1068/p5343) | ✅ |
| Người lái hai tầng (bài gốc của ý tưởng nhìn trước) | E. Donges, "A two-level model of driver steering behavior", *Human Factors* 20(6), 691–707, 1978. DOI [10.1177/001872087802000607](https://doi.org/10.1177/001872087802000607) | ✅ |
| Cánh tay người lái (cơ bắp như lò xo và giảm chấn) | A. J. Pick, D. J. Cole, "A mathematical model of driver steering control including neuromuscular dynamics", *J. Dyn. Sys., Meas., Control* 130(3), 031004, 2008. DOI [10.1115/1.2837452](https://doi.org/10.1115/1.2837452) | ✅ |
| Người lái: mắt và tay trong cùng một mô hình | C. Sentouh, P. Chevrel, F. Mars, F. Claveau, "A sensorimotor driver model for steering control", IEEE SMC, 2462–2467, 2009. DOI [10.1109/ICSMC.2009.5346350](https://doi.org/10.1109/ICSMC.2009.5346350) | ✅ |
| Mặt đường nghiêng làm sai lệch cảm biến gia tốc | H. E. Tseng, "Dynamic estimation of road bank angle", *Vehicle System Dynamics* 36(4–5), 307–328, 2001 | ⚠️ |

## Phần nhóm tự làm, không có paper riêng

- **Ước lượng độ lệch cảm biến cùng lúc với thông số lốp** (mô-đun a): mẹo chuẩn trong nhận dạng hệ thống, không thuộc một bài cụ thể nào.
- **Trục lái 1 khối khi ước lượng, 2 khối khi mô phỏng:** nhóm chọn để đơn giản hoá. Các bài EPS ở trên dùng cả hai loại mô hình.
- **Tính ngược mô-men motor EPS từ góc vô-lăng** trong simulator: cách làm riêng của repo này.
