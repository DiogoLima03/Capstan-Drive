classdef EcatStatus < Simulink.IntEnumType
    enumeration
        OK(19)               % drive found, in OP, ready to switch on
        InitFailed(18)      % ec_init failed, unknown reason
        EthInitFailed(17)  % HAL_ETH_Init failed
        NoLink(16)         % no Ethernet link (cable, drive off)
        EthStartFailed(15) % HAL_ETH_Start failed
        NoFrameSent(14)    % no frame could be sent
        NoReply(13)        % frames sent, nothing came back
        NotProcessed(12)   % frames back, no slave processed them
        TxFault(11)        % MAC sent no good frames (TX pins)
        RxCrcErrors(10)    % frames back with CRC errors (RX pins)
        RxDropped(9)      % frames back, dropped by Rx DMA
        PinMode(8)        % an Ethernet pin not in Ethernet mode
        WrongSlave(7)      % slave 1 is not a C5-E
        MappingRefused(6)  % PDO-mapping SDO write refused
        NoSafeOp(5)        % drive did not reach SAFE-OP
        PdoSize(4)         % process data smaller than expected
        NoOp(3)            % drive did not reach OP
        OpRefused(2)     % OP refused, AL status code (raw value -1000..-999999)
        DriveError(1)    % drive not ready, stored drive error (raw value <= -1000000)
        Unknown(0)          % anything else
    end
    methods (Static)
        function v = getDefaultValue(), v = EcatStatus.Unknown; end
        function b = addClassNameToEnumNames(), b = true; end
    end
end