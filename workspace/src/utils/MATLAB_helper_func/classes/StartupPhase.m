classdef StartupPhase < Simulink.IntEnumType
    %STARTUPPHASE What the start-up sequence (startup_seq_core) is doing.
    enumeration
        PassThrough(0)    % normal experiment: enable/torque from the experiment
        Sweep(1)          % motor off, user moves end effector end stop to end stop
        FindIndex(2)      % motor on at torque 0 (open loop), user pushes past the index
        MoveToCenter(3)   % closed loop, setpoint ramps to the centre
        Hold(4)           % closed loop, holding the centre
        Off(5)            % motor off
        Fault(6)          % position error too large while holding -> motor off
    end
    methods (Static)
        function v = getDefaultValue(),         v = StartupPhase.Off; end
        function t = addClassNameToEnumNames(), t = true;             end
    end
end
