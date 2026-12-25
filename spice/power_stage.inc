* Synchronous buck power stage, open loop.
* Expects: vin, duty, il_init, vc_init (operating_point.inc) and the shared
* component values (parameters.inc).

.param t_sw = {1/fsw}
.param t_edge_gate = 2n

* Dead time delays each turn-on edge, as an STM32 timer does, so the high side
* conducts for duty*t_sw - t_dead. Pulses are placed so that the 0.5 V switch
* threshold is crossed at exactly those instants.
Vgh gh 0 PULSE(0 1 {t_dead - t_edge_gate/2} {t_edge_gate} {t_edge_gate}
+ {duty*t_sw - t_dead - t_edge_gate} {t_sw})
Vgl gl 0 PULSE(0 1 {duty*t_sw + t_dead - t_edge_gate/2} {t_edge_gate} {t_edge_gate}
+ {t_sw - duty*t_sw - t_dead - t_edge_gate} {t_sw})

.model fet sw(ron={r_on} roff=10meg vt=0.5 vh=0)
.model body d(is={d_is} n={d_n} rs={d_rs})

* Zero-volt sources separate channel current from body-diode current so that
* each loss mechanism can be measured on its own.
Vin  in 0 {vin}
Shs  in  hs gh 0 fet off
Vhs  hs  sw 0
Dhsk dh  in body
Vdh  sw  dh 0
Sls  sw  ls gl 0 fet off
Vls  ls  0  0
Dlsk dl  sw body
Vdl  0   dl 0

Lout sw  lx  {l_out} ic={il_init}
Rdcr lx  out {r_dcr}
Resr out cx  {r_esr}
Cout cx  0   {c_out} ic={vc_init}

.options method=trap reltol=1e-4 abstol=1e-9 vntol=1e-7
.save time v(out) v(sw) v(in) v(cx) i(Lout) i(Vin) i(Vhs) i(Vls) i(Vdh) i(Vdl)
