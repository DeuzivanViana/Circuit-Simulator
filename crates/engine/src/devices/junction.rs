//! Shared PN-junction math (SPICE3 style).

/// Exponential clipped above `EXP_LIMIT` with linear continuation, preventing overflow
/// while keeping the derivative continuous.
pub const EXP_LIMIT: f64 = 80.0;

#[inline]
pub fn safe_exp(x: f64) -> (f64, f64) {
    if x > EXP_LIMIT {
        let e = EXP_LIMIT.exp();
        (e * (1.0 + x - EXP_LIMIT), e)
    } else {
        let e = x.exp();
        (e, e)
    }
}

/// Critical voltage above which junction limiting is applied.
pub fn vcrit(n_vt: f64, is: f64) -> f64 {
    n_vt * (n_vt / (std::f64::consts::SQRT_2 * is)).ln()
}

/// SPICE `pnjlim`: limit the change of a junction voltage between Newton iterations.
pub fn pnjlim(vnew: f64, vold: f64, n_vt: f64, vcrit: f64) -> f64 {
    if vnew > vcrit && (vnew - vold).abs() > 2.0 * n_vt {
        if vold > 0.0 {
            let arg = 1.0 + (vnew - vold) / n_vt;
            if arg > 0.0 {
                vold + n_vt * arg.ln()
            } else {
                vcrit
            }
        } else {
            n_vt * (vnew / n_vt).ln()
        }
    } else {
        vnew
    }
}

/// SPICE `fetlim`-like limiting for MOSFET gate voltages.
pub fn fetlim(vnew: f64, vold: f64, vto: f64) -> f64 {
    let vtsthi = (2.0 * (vold - vto)).abs() + 2.0;
    let vtstlo = vtsthi / 2.0 + 2.0;
    let vtox = vto + 3.5;
    let delv = vnew - vold;
    let mut v = vnew;
    if vold >= vto {
        if vold >= vtox {
            if delv <= 0.0 {
                if vnew >= vtox {
                    if -delv > vtstlo {
                        v = vold - vtstlo;
                    }
                } else {
                    v = v.max(vto + 2.0);
                }
            } else if delv >= vtsthi {
                v = vold + vtsthi;
            }
        } else if delv <= 0.0 {
            v = v.max(vto - 0.5);
        } else {
            v = v.min(vto + 4.0);
        }
    } else if delv <= 0.0 {
        if -delv > vtsthi {
            v = vold - vtsthi;
        }
    } else {
        let vtemp = vto + 0.5;
        if vnew <= vtemp {
            if delv > vtstlo {
                v = vold + vtstlo;
            }
        } else {
            v = vtemp;
        }
    }
    v
}

/// Junction depletion capacitance with the standard forward-bias linearisation (FC = 0.5).
pub fn depletion_capacitance(v: f64, cj0: f64, vj: f64, m: f64) -> f64 {
    if cj0 == 0.0 {
        return 0.0;
    }
    let fc = 0.5;
    if v < fc * vj {
        cj0 / (1.0 - v / vj).powf(m)
    } else {
        let f1 = (1.0 - fc).powf(1.0 + m);
        cj0 / f1 * (1.0 - fc * (1.0 + m) + m * v / vj)
    }
}

/// SPICE `limvds`: limit drain-source voltage changes between iterations.
pub fn limvds(vnew: f64, vold: f64) -> f64 {
    if vold >= 3.5 {
        if vnew > vold {
            vnew.min(3.0 * vold + 2.0)
        } else if vnew < 3.5 {
            vnew.max(2.0)
        } else {
            vnew
        }
    } else if vnew > vold {
        vnew.min(4.0)
    } else {
        vnew.max(-0.5)
    }
}
