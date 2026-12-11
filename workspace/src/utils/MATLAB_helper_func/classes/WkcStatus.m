classdef WkcStatus < Simulink.IntEnumType
    enumeration
        PinError(0)      % an Ethernet pin is not in Ethernet mode
        ForeignFrame(1)   % a non-EtherCAT frame arrived (test frame only)
        NoReply(2)        % nothing came back / init failed
        NotProcessed(3)    % frame came back, no slave handled it
        InputsOnly(4)      % drive sends data but ignores setpoints (not in OP)
        OutputsOnly(5)     % drive takes setpoints, sends no data
        OK(6)              % full exchange, drive in OP
        Other(7)          % any other value
    end
    methods (Static)
        function v = getDefaultValue(), v = WkcStatus.NoReply; end
        function b = addClassNameToEnumNames(), b = true; end         
    end
end