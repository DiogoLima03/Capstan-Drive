classdef SystemSym < Simulink.IntEnumType
    enumeration
        Experiment(1)       % real hardware (STM32 blocks, EtherCAT, sensors)
        SpringSim(2)        % simulation: capstan + moving body between two springs (mass-spring-damper)
        TwoBodySpringSim(3) % simulation: capstan with motor and axle + cable stiffness and friction and then linear moving mass
    end
end
