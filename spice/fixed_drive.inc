* Constant supply and constant-duty complementary gate drive.

Vin in 0 {vin}

.param t_sw = {1/fsw}
.param t_edge_gate = 2n

* Dead time delays each turn-on edge, as an STM32 timer does, so the high side
* conducts for duty*t_sw - t_dead. Pulses are placed so that the 0.5 V switch
* threshold is crossed at exactly those instants.
Vgh gh 0 PULSE(0 1 {t_dead - t_edge_gate/2} {t_edge_gate} {t_edge_gate}
+ {duty*t_sw - t_dead - t_edge_gate} {t_sw})
Vgl gl 0 PULSE(0 1 {duty*t_sw + t_dead - t_edge_gate/2} {t_edge_gate} {t_edge_gate}
+ {t_sw - duty*t_sw - t_dead - t_edge_gate} {t_sw})
