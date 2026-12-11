classdef MotorEnable < Simulink.IntEnumType
    enumeration
        Off(0)
        On(1)
    end
    methods (Static)
        function v = getDefaultValue(),         v = MotorEnable.Off; end
        function t = addClassNameToEnumNames(), t = true;            end
    end
end