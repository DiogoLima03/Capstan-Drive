classdef MotorMode < Simulink.IntEnumType
    enumeration
        TorqueCommands(4)
        VelocityCommands(3)
        PositionCommands(1)  % Profile Position (6060h = 1)
    end
    methods (Static)
        function v = getDefaultValue(), v = MotorMode.TorqueCommands; end
        function b = addClassNameToEnumNames(), b = true; end         
    end
end