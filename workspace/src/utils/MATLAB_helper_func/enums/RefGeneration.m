classdef RefGeneration < Simulink.IntEnumType
    % Motor torque reference (Reference Generation variant subsystem).
    % All references are in mNm and stay 0 until config.ref.t_start.
    enumeration
        Constant(1)      % constant torque config.ref.constant.tau
        Sine(2)          % one sine: amplitude, frequency, number of cycles
        ExpSine(3)       % exponential (logarithmic) sine sweep f0 -> f1, for system identification
        SineSequence(4)  % several sines one after the other (rows of config.ref.seq.table)
        Regulation(5)    % old
        Trajectory(6)    % old
    end
    methods (Static)
        function v = getDefaultValue(), v = RefGeneration.Constant; end
        function b = addClassNameToEnumNames(), b = true; end
    end
end
