* Synchronous buck power stage, without its sources.
* Expects a supply at node in, gate signals gh and gl (0 V off, 1 V on), the
* initial state il_init and vc_init, and the shared values in parameters.inc.

.model fet sw(ron={r_on} roff=10meg vt=0.5 vh=0)
.model body d(is={d_is} n={d_n} rs={d_rs})

* Zero-volt sources separate channel current from body-diode current so that
* each loss mechanism can be measured on its own.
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
