function [en, tq, phase, th_min, th_max, center_w, idx_in, idx_found, ref] = ...
    startup_seq_core(cmd, theta, sw, en_exp, tq_exp, center_saved)
%STARTUP_SEQ_CORE Start-up sequence of the capstan drive, runs on the board every 1 ms.
%   Called from the MATLAB Function block "startup_seq" in front of cia402.
%
%   cmd          uint8, set live from MATLAB (Simulink.Parameter startup_cmd):
%                  0 pass-through (normal experiment)   1 sweep (motor off)
%                  2 find index (motor on, torque 0)     3 move to centre and hold
%                  other: motor off
%   theta        multi-turn AS5047P angle [rad] (Rotary Encoder 'angle')
%   sw           Statusword 6041h (bit 15 = closed loop active = index seen)
%   en_exp       MotorEnable from the experiment (used in pass-through)
%   tq_exp       int16 torque setpoint from the experiment [permille] (pass-through)
%   center_saved centre from an earlier start-up, wrapped to [0, 2*pi) [rad]
%                (Simulink.Parameter startup_center); used by cmd 3 when no sweep
%                was done in this run.
%
%   The AS5047P zero is the encoder index. The drive cannot drive the motor in open
%   loop (overcurrent), so the drive never moves anything before the index is seen:
%   the user moves the end effector by hand in steps 1 and 2.

Ts     = 0.001;   % [s]
KP     = 675;     % [permille/rad]   stiffness (v1 500 + 35 %)
KD     = 20.25;   % [permille/(rad/s)] damping  (v1 15 + 35 %)
KI     = 0;       % [permille/(rad*s)] integral off (was 10000 in v2)
TQ_LIM = 150;     % [permille]       torque limit while moving/holding (as v1)
V_MOVE = 1.0;     % [rad/s]          setpoint speed towards the centre (v1 0.3)
W_FILT = 0.1;     % [-]              speed filter weight of the new sample (as v1, tau ~ 10 ms)
E_MAX  = 1.0;     % [rad]            position error that trips a fault
TWO_PI = 2*pi;

persistent prev_cmd thmin thmax c_run c_valid w th_prev r tgt fault ui
if isempty(prev_cmd)
    prev_cmd = uint8(255);
    thmin = theta; thmax = theta; c_run = theta; c_valid = false;
    w = 0; th_prev = theta; r = theta; tgt = theta; fault = false; ui = 0;
end

% filtered speed [rad/s]
w = (1 - W_FILT)*w + W_FILT*(theta - th_prev)/Ts;
th_prev = theta;

idx_found = bitand(uint16(sw), uint16(32768)) ~= 0;
entering  = cmd ~= prev_cmd;

en    = MotorEnable.Off;
tq    = int16(0);
phase = StartupPhase.Off;

switch cmd
    case uint8(0)                                   % normal experiment
        en = en_exp; tq = tq_exp; phase = StartupPhase.PassThrough;

    case uint8(1)                                   % sweep, motor off
        if entering
            thmin = theta; thmax = theta; c_valid = false; fault = false;
        end
        thmin = min(thmin, theta);
        thmax = max(thmax, theta);
        c_run   = 0.5*(thmin + thmax);
        c_valid = (thmax - thmin) > 0.05;
        phase = StartupPhase.Sweep;

    case uint8(2)                                   % find index, torque 0
        en = MotorEnable.On;
        phase = StartupPhase.FindIndex;

    case uint8(3)                                   % move to centre and hold
        if entering
            r = theta; fault = false; ui = 0;
            if c_valid
                tgt = c_run;                        % centre from this run's sweep
            else                                    % saved centre, nearest equivalent
                tgt = theta + wrap_pi(center_saved - theta);
            end
        end
        if fault
            phase = StartupPhase.Fault;
        elseif ~idx_found
            en = MotorEnable.On;                    % still open loop: wait, torque 0
            phase = StartupPhase.FindIndex;
        else
            en = MotorEnable.On;
            step = V_MOVE*Ts;
            if abs(tgt - r) <= step
                r = tgt; phase = StartupPhase.Hold;
            else
                r = r + step*sign(tgt - r); phase = StartupPhase.MoveToCenter;
            end
            e = r - theta;
            if abs(e) > E_MAX
                fault = true; en = MotorEnable.Off; phase = StartupPhase.Fault; ui = 0;
            else
                if KI > 0 && phase == StartupPhase.Hold   % integral only at the target
                    ui = min(max(ui + KI*e*Ts, -TQ_LIM), TQ_LIM);   % anti-windup clamp
                end
                u = KP*e - KD*w + ui;
                u = min(max(u, -TQ_LIM), TQ_LIM);
                tq = int16(round(u));
            end
        end

    otherwise                                       % motor off
        phase = StartupPhase.Off;
end
prev_cmd = cmd;

th_min = thmin;
th_max = thmax;
if c_valid
    center_w = mod(c_run, TWO_PI);
else
    center_w = center_saved;
end
idx_in = floor(thmax/TWO_PI) ~= floor(thmin/TWO_PI);   % a multiple of 2*pi (= index) lies in the sweep
ref = r;
end

function y = wrap_pi(x)
y = mod(x + pi, 2*pi) - pi;
end
