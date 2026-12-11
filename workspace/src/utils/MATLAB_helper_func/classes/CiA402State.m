classdef CiA402State < Simulink.IntEnumType
    enumeration
        NotReady(0)
        SwitchOnDisabled(1)
        ReadyToSwitchOn(2)
        SwitchedOn(3)
        OperationEnabled(4)
        QuickStop(5)
        Fault(6)
    end
    methods (Static)
        function v = getDefaultValue(), v = CiA402State.NotReady; end
        function b = addClassNameToEnumNames(), b = true; end         
    end
end