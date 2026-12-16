classdef RefGeneration < Simulink.IntEnumType
    % Motor torque reference (Reference Generation variant subsystem).
    % All references are in Nm (SI) and stay 0 until config.ref.t_start.
    enumeration
        Constant(1)      % constant torque config.ref.constant.tau
        Sine(2)          % one sine: amplitude, frequency, number of cycles
        ExpSine(3)       % exponential (logarithmic) sine sweep f0 -> f1, for system identification
        SineSequence(4)  % several sines one after the other (rows of config.ref.seq.table)
        Regulation(5)    % old
        Trajectory(6)    % old
        Ramp(7)          % linear torque ramp 0 -> dir*tau_max over T seconds, then hold (direction / sign check)
        Staircase(8)     % torque steps 0 -> +tau_max -> -tau_max -> 0, hold t_hold per level (static hysteresis)
    end
    methods (Static)
        function v = getDefaultValue(), v = RefGeneration.Constant; end
        function b = addClassNameToEnumNames(), b = true; end
    end
end
