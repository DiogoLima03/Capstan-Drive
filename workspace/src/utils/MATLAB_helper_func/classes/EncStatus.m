classdef EncStatus < Simulink.IntEnumType
    enumeration
        OK(0)            % valid angle
        ErrorFlag(1)     % AS5047P sets bit 14: last command had an error (see ERRFL 0x0001)
        ParityError(2)   % frame corrupted on the SPI line (noise, wiring)
        NoResponse(3)    % 0xFFFF or 0x0000: MISO floating / chip not answering
    end
    methods (Static)
        function v = getDefaultValue(), v = EncStatus.NoResponse; end
        function b = addClassNameToEnumNames(), b = true; end         
    end
end