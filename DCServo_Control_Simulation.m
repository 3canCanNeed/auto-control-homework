clc;
clear;
close all;
 
%% ============================================================
%直流伺服电机位置控制系统PID控制器设计与MATLAB仿真性能评估
%
% 被控对象：直流伺服电机
% 被控量：电机转角位置 theta(t)
% 控制量：电枢电压 ua(t)
% 传感器：理想位置传感器，反馈系数 H(s)=1
%
% 控制器：
% 1） P比例控制
% 2） PID 控制 PIDF
% 3）超前校正控制
%% ============================================================
 
%% 1. 建立电机模型
 
s = tf('s');
 
% 电机参数
J = 0.01;      % 转动惯量 kg*m^2
B = 0.1;       % 粘性阻尼系数 N*m*s/rad
K = 0.01;      % 电机转矩系数/反电动势系数
R = 1;         % 电枢电阻 Ohm
L = 0.5;       % 电枢电感 H
 
% 直流伺服电机位置传递函数
% G(s) = Theta(s) / Ua(s)
G = K / (s * ((J*s + B)*(L*s + R) + K^2));
 
disp('================ 直流伺服电机传递函数 G(s) = theta(s)/ua(s) ================');
G
 
% 理想位置传感器模型
H = 1;
 
%% 2. 仿真时间与输入信号
 
t = 0:0.001:8;       % 仿真时间
theta_ref = 1;       % 给定位置指令，单位 rad
 
%% 3. 开环响应分析
 
figure('Name','开环位置响应');
step(theta_ref * G, t);
grid on;
title('直流伺服电机开环位置响应');
xlabel('时间 / s');
ylabel('电机角位置 \theta / rad');
 
%% 4. 控制器设计
 
%% 4.1 比例控制器 P
Kp_P = 6;     
C_P = Kp_P;
 
%% 4.2 PIDF 控制器设计
% C_PID(s)=Kp+Ki/s+Kd*N*s/(s+N)
 
Kp_pid = 12;    
Ki_pid = 0.03;  
Kd_pid = 4;    
N_pid  = 10;    
 
C_PID = Kp_pid + Ki_pid/s + Kd_pid * (N_pid*s)/(s + N_pid);
 
disp('================ PIDF 控制器 C_PID(s) ================');
C_PID
 
%% 4.3 超前校正控制器设计
% 超前校正器形式：
% C_lead(s) = Kc * (T*s + 1) / (alpha*T*s + 1)
% 其中 0 < alpha < 1
 
% 设计目标
wc_des = 2.5;          
PM_des = 62;           
PM_extra = 5;        
 
% 计算被控对象在期望穿越频率处的幅值和相角
Gjwc = evalfr(G, 1j*wc_des);
magG = abs(Gjwc);
phaseG = angle(Gjwc) * 180/pi;
 
% 修正相角范围，保证使用负相角
if phaseG > 0
    phaseG = phaseG - 360;
end
 
PM_current = 180 + phaseG;
 
% 所需最大超前相角
phi_need_deg = PM_des - PM_current + PM_extra;
 
% 限制超前相角，防止参数过激
phi_need_deg = max(5, min(phi_need_deg, 60));
 
phi_need = phi_need_deg * pi/180;
 
% 根据最大超前相角计算 alpha
alpha = (1 - sin(phi_need)) / (1 + sin(phi_need));
 
% 最大相位超前发生在 wm = 1/(T*sqrt(alpha))
T_lead = 1 / (wc_des * sqrt(alpha));
 
% 无增益超前校正器
C_lead_0 = (T_lead*s + 1) / (alpha*T_lead*s + 1);
 
% 计算增益，使校正后系统在 wc_des 处幅值约为 1
magLead0 = abs(evalfr(C_lead_0, 1j*wc_des));
K_lead = 1 / (magG * magLead0);
 
% 最终超前校正器
C_Lead = K_lead * C_lead_0;
 
disp('================ 超前校正器参数 ================');
fprintf('期望穿越频率 wc_des = %.4f rad/s\n', wc_des);
fprintf('当前相角裕度估计 PM_current = %.4f deg\n', PM_current);
fprintf('所需超前相角 phi_need = %.4f deg\n', phi_need_deg);
fprintf('alpha = %.6f\n', alpha);
fprintf('T_lead = %.6f\n', T_lead);
fprintf('K_lead = %.6f\n', K_lead);
 
disp('================ 超前校正器 C_Lead(s) ================');
C_Lead
 
%% 5. 闭环系统建立
 
% 开环传递函数
L_P    = C_P    * G * H;
L_PID  = C_PID  * G * H;
L_Lead = C_Lead * G * H;
 
% 单位负反馈闭环传递函数
T_P    = feedback(L_P, 1);
T_PID  = feedback(L_PID, 1);
T_Lead = feedback(L_Lead, 1);
 
% 化简模型
T_P    = minreal(T_P, 1e-6);
T_PID  = minreal(T_PID, 1e-6);
T_Lead = minreal(T_Lead, 1e-6);
 
%% 6. 阶跃位置响应对比
 
figure('Name','不同控制器位置响应对比');
step(theta_ref*T_P, theta_ref*T_PID, theta_ref*T_Lead, t);
grid on;
legend('P控制', 'PIDF控制', '超前校正控制', 'Location', 'best');
title('直流伺服电机位置闭环响应对比');
xlabel('时间 / s');
ylabel('电机角位置 \theta / rad');
 
%% 7. 局部放大图
 
figure('Name','位置响应局部放大');
step(theta_ref*T_P, theta_ref*T_PID, theta_ref*T_Lead, 0:0.001:3);
grid on;
legend('P控制', 'PIDF控制', '超前校正控制', 'Location', 'best');
title('直流伺服电机位置响应局部放大图');
xlabel('时间 / s');
ylabel('电机角位置 \theta / rad');
 
%% 8. 控制电压输出对比
% 控制电压 ua(s)/theta_ref(s) = C(s)/(1+C(s)G(s))
% 注意：由于 PID 已经使用 PIDF，因此这里不会出现非因果报错。
 
U_P    = minreal(feedback(C_P, G), 1e-6);
U_PID  = minreal(feedback(C_PID, G), 1e-6);
U_Lead = minreal(feedback(C_Lead, G), 1e-6);
 
%% 8. 控制电压输出对比
% 控制电压 ua(s)/theta_ref(s) = C(s)/(1+C(s)G(s))
 
U_P    = minreal(feedback(C_P, G), 1e-6);
U_PID  = minreal(feedback(C_PID, G), 1e-6);
U_Lead = minreal(feedback(C_Lead, G), 1e-6);
 
% 使用平滑位置指令，避免理想阶跃导致控制电压瞬时过大
t_u = 0:0.001:8;
Tr = 0.2;                         % 位置指令上升时间，单位 s
r_u = theta_ref * (1 - exp(-t_u/Tr));
 
% 计算控制电压响应
u_P    = lsim(U_P, r_u, t_u);
u_PID  = lsim(U_PID, r_u, t_u);
u_Lead = lsim(U_Lead, r_u, t_u);
 
figure('Name','控制电压输出对比');
plot(t_u, u_P, 'LineWidth', 1.5);
hold on;
plot(t_u, u_PID, 'LineWidth', 1.5);
plot(t_u, u_Lead, 'LineWidth', 1.5);
grid on;
 
legend('P控制电压', 'PIDF控制电压', '超前校正控制电压', 'Location', 'best');
title('不同控制器下的控制电压输出对比');
xlabel('时间 / s');
ylabel('电枢电压 u_a / V');
xlim([0 8]);
 
%% 9. 开环频率特性对比
% 这里手动绘制Bode图，避免margin函数自动生成英文标题
 
% 设置频率范围
w = logspace(-1, 3, 1000);     % 0.1 ~ 1000 rad/s
 
% 计算三种开环系统的Bode数据
[mag_P, phase_P]       = bode(L_P, w);
[mag_PID, phase_PID]   = bode(L_PID, w);
[mag_Lead, phase_Lead] = bode(L_Lead, w);
 
% 转换数据格式
mag_P       = squeeze(mag_P);
mag_PID     = squeeze(mag_PID);
mag_Lead    = squeeze(mag_Lead);
 
phase_P     = squeeze(phase_P);
phase_PID   = squeeze(phase_PID);
phase_Lead  = squeeze(phase_Lead);
 
% 幅值转换为dB
mag_P_dB    = 20*log10(mag_P);
mag_PID_dB  = 20*log10(mag_PID);
mag_Lead_dB = 20*log10(mag_Lead);
 
% 绘制三种控制器开环Bode图对比
figure('Name','不同控制器开环Bode图对比');
 
subplot(2,1,1);
semilogx(w, mag_P_dB, 'LineWidth', 1.5);
hold on;
semilogx(w, mag_PID_dB, 'LineWidth', 1.5);
semilogx(w, mag_Lead_dB, 'LineWidth', 1.5);
grid on;
yline(0, 'k--', 'LineWidth', 1);
ylabel('幅值 / dB');
title('不同控制器下的开环Bode图对比');
legend('P控制开环', 'PIDF控制开环', '超前校正开环', 'Location', 'best');
 
subplot(2,1,2);
semilogx(w, phase_P, 'LineWidth', 1.5);
hold on;
semilogx(w, phase_PID, 'LineWidth', 1.5);
semilogx(w, phase_Lead, 'LineWidth', 1.5);
grid on;
yline(-180, 'k--', 'LineWidth', 1);
xlabel('频率 / (rad/s)');
ylabel('相位 / deg');
legend('P控制开环', 'PIDF控制开环', '超前校正开环', 'Location', 'best');
 
 
%% 9.1 稳定裕度数值计算
% 注意：这里margin只用于计算数值，不直接画图
 
[Gm_P, Pm_P, Wcg_P, Wcp_P]             = margin(L_P);
[Gm_PID, Pm_PID, Wcg_PID, Wcp_PID]     = margin(L_PID);
[Gm_Lead, Pm_Lead, Wcg_Lead, Wcp_Lead] = margin(L_Lead);
 
% 幅值裕度转换为dB
if isinf(Gm_P)
    Gm_P_dB = Inf;
else
    Gm_P_dB = 20*log10(Gm_P);
end
 
if isinf(Gm_PID)
    Gm_PID_dB = Inf;
else
    Gm_PID_dB = 20*log10(Gm_PID);
end
 
if isinf(Gm_Lead)
    Gm_Lead_dB = Inf;
else
    Gm_Lead_dB = 20*log10(Gm_Lead);
end
 
fprintf('\n================ 稳定裕度计算结果 ================\n');
fprintf('P控制：       Gm = %.4f dB,  Pm = %.4f deg,  Wcp = %.4f rad/s\n', ...
    Gm_P_dB, Pm_P, Wcp_P);
 
fprintf('PIDF控制：    Gm = %.4f dB,  Pm = %.4f deg,  Wcp = %.4f rad/s\n', ...
    Gm_PID_dB, Pm_PID, Wcp_PID);
 
fprintf('超前校正控制：Gm = %.4f dB,  Pm = %.4f deg,  Wcp = %.4f rad/s\n', ...
    Gm_Lead_dB, Pm_Lead, Wcp_Lead);
 
 
%% 9.2 超前校正后开环系统Bode图及稳定裕度
% 这张图专门展示超前校正后的稳定裕度
 
figure('Name','超前校正后Bode图及稳定裕度');
 
subplot(2,1,1);
semilogx(w, mag_Lead_dB, 'LineWidth', 1.5);
hold on;
grid on;
yline(0, 'k--', 'LineWidth', 1);
 
% 标出幅值穿越频率 Wcp
if ~isnan(Wcp_Lead) && Wcp_Lead > 0
    yl = ylim;
    plot([Wcp_Lead, Wcp_Lead], yl, 'r--', 'LineWidth', 1.2);
end
 
ylabel('幅值 / dB');
 
if isinf(Gm_Lead_dB)
    title(sprintf('超前校正后开环系统Bode图及稳定裕度：Gm=Inf，Pm=%.2f deg', Pm_Lead));
else
    title(sprintf('超前校正后开环系统Bode图及稳定裕度：Gm=%.2f dB，Pm=%.2f deg', Gm_Lead_dB, Pm_Lead));
end
 
subplot(2,1,2);
semilogx(w, phase_Lead, 'LineWidth', 1.5);
hold on;
grid on;
yline(-180, 'k--', 'LineWidth', 1);
 
% 标出幅值穿越频率 Wcp
if ~isnan(Wcp_Lead) && Wcp_Lead > 0
    yl = ylim;
    plot([Wcp_Lead, Wcp_Lead], yl, 'r--', 'LineWidth', 1.2);
end
 
xlabel('频率 / (rad/s)');
ylabel('相位 / deg');
%% 10. 闭环零极点分布对比
 
figure('Name','闭环零极点图');
pzmap(T_P, T_PID, T_Lead);
grid on;
legend('P控制', 'PIDF控制', '超前校正控制', 'Location', 'best');
title('不同控制器下闭环系统零极点分布');
 
%% 11. 根轨迹分析
 
figure('Name','原系统根轨迹');
rlocus(G);
hold on;
grid on;
 
p_P = pole(T_P);
plot(real(p_P), imag(p_P), 'rp', ...
    'MarkerSize', 10, 'MarkerFaceColor', 'r');
 
title('未校正直流伺服电机系统根轨迹');
xlabel('实轴 / s^{-1}');
ylabel('虚轴 / s^{-1}');
legend('根轨迹', 'P控制实际闭环极点', 'Location', 'best');
 
figure('Name','PIDF校正后根轨迹');
rlocus(C_PID*G);
hold on;
grid on;

p_PID = pole(T_PID);
plot(real(p_PID), imag(p_PID), 'rp', ...
    'MarkerSize', 10, 'MarkerFaceColor', 'r');

title('PIDF校正后系统根轨迹');
xlabel('实轴 / s^{-1}');
ylabel('虚轴 / s^{-1}');
legend('根轨迹', 'PIDF控制实际闭环极点', 'Location', 'best');
 
figure('Name','超前校正后根轨迹');
rlocus(C_Lead*G);
hold on;
grid on;
 
p_Lead = pole(T_Lead);
plot(real(p_Lead), imag(p_Lead), 'rp', ...
    'MarkerSize', 10, 'MarkerFaceColor', 'r');
 
title('超前校正后系统根轨迹');
xlabel('实轴 / s^{-1}');
ylabel('虚轴 / s^{-1}');
legend('根轨迹', '超前校正实际闭环极点', 'Location', 'best');
 
disp('================ 闭环极点检查 ================');
 
disp('P控制闭环极点：');
pole(T_P)
 
disp('PIDF控制闭环极点：');
pole(T_PID)
 
disp('超前校正控制闭环极点：');
pole(T_Lead)
%% 12. 负载扰动响应分析
% 负载扰动作用在机械方程中：
% J*domega/dt + B*omega = K*ia - TL
%
% 可推出负载转矩 TL 到角位置 theta 的传递函数：
% Gd(s) = theta(s)/TL(s) = -(L*s+R) / [s*((J*s+B)*(L*s+R)+K^2)]
 
Gd = -(L*s + R) / (s * ((J*s + B)*(L*s + R) + K^2));
 
% 闭环扰动传递函数 theta(s)/TL(s) = Gd(s)/(1+C(s)G(s))
Td_P    = minreal(Gd / (1 + C_P*G), 1e-6);
Td_PID  = minreal(Gd / (1 + C_PID*G), 1e-6);
Td_Lead = minreal(Gd / (1 + C_Lead*G), 1e-6);
 
%% 单独设置扰动响应仿真时间
% 注意：这里不要再用前面的 t = 0:0.001:8
% 因为前面的 t 只仿真到 8 s，所以图像 8 s 以后没有数据
 
t_dist = 0:0.001:30;        % 扰动响应单独仿真到 30 s
 
%% 设置负载扰动信号
% 在 3 s 时刻加入 0.02 N*m 的阶跃负载扰动
 
TL = zeros(size(t_dist));
TL(t_dist >= 3) = 0.02;
 
%% 计算负载扰动下的位置偏差响应
 
y_dist_P    = lsim(Td_P, TL, t_dist);
y_dist_PID  = lsim(Td_PID, TL, t_dist);
y_dist_Lead = lsim(Td_Lead, TL, t_dist);
 
%% 绘制扰动响应图
 
figure('Name','负载扰动下位置偏差响应');
 
plot(t_dist, y_dist_P, 'LineWidth', 1.5);
hold on;
plot(t_dist, y_dist_PID, 'LineWidth', 1.5);
plot(t_dist, y_dist_Lead, 'LineWidth', 1.5);
 
grid on;
legend('P控制', 'PIDF控制', '超前校正控制', 'Location', 'best');
title('负载扰动作用下的位置偏差响应');
xlabel('时间 / s');
ylabel('由负载扰动引起的位置偏差 / rad');
 
xlim([0 30]);
grid on;
legend('P控制', 'PIDF控制', '超前校正控制', 'Location', 'best');
title('负载扰动作用下的位置偏差响应');
xlabel('时间 / s');
ylabel('由负载扰动引起的位置偏差 / rad');
xlim([0 8]);
 
%% 13. 阶跃响应性能指标计算
 
controller_name = {'P控制'; 'PIDF控制'; '超前校正控制'};
sys_list = {T_P; T_PID; T_Lead};
 
RiseTime = zeros(3,1);
SettlingTime = zeros(3,1);
Overshoot = zeros(3,1);
Peak = zeros(3,1);
SteadyStateError = zeros(3,1);
 
for k = 1:3
    info = stepinfo(theta_ref*sys_list{k}, 'SettlingTimeThreshold', 0.02);
    
    RiseTime(k) = info.RiseTime;
    SettlingTime(k) = info.SettlingTime;
    Overshoot(k) = info.Overshoot;
    Peak(k) = info.Peak;
    
    final_value = dcgain(theta_ref*sys_list{k});
    SteadyStateError(k) = abs(theta_ref - final_value);
end
 
PerformanceTable = table(controller_name, RiseTime, SettlingTime, Overshoot, Peak, SteadyStateError);
 
disp('================ 阶跃响应性能指标对比 ================');
disp(PerformanceTable);
 
%% 14. 频域稳定裕度计算
 
loop_list = {L_P; L_PID; L_Lead};
 
GainMargin_dB = zeros(3,1);
PhaseMargin_deg = zeros(3,1);
GainCrossFreq = zeros(3,1);
PhaseCrossFreq = zeros(3,1);
 
for k = 1:3
    [Gm, Pm, Wcg, Wcp] = margin(loop_list{k});
    
    if isinf(Gm)
        GainMargin_dB(k) = Inf;
    else
        GainMargin_dB(k) = 20*log10(Gm);
    end
    
    PhaseMargin_deg(k) = Pm;
    GainCrossFreq(k) = Wcg;
    PhaseCrossFreq(k) = Wcp;
end
 
MarginTable = table(controller_name, GainMargin_dB, PhaseMargin_deg, GainCrossFreq, PhaseCrossFreq);
 
disp('================ 频域稳定裕度对比 ================');
disp(MarginTable);
 
%% 15. 输出结论
 
disp('================ 仿真分析总结 ================');
disp('1.P控制器架构简洁易实现，但动态调节特性较差，抑制外部干扰的效果一般。');
disp('2. PIDF 控制器可有效提升系统响应速率，依靠积分作用消除稳态偏差。');
disp('3. 超前校正装置能够增大系统相角裕度，同步优化系统响应速度与稳定程度。');
disp('4. 结合阶跃响应曲线、伯德图、根轨迹曲线及扰动响应曲线，可全面对比不同控制器的综合控制性能。');
