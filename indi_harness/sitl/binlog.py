"""ArduPilot .BIN dataflash adapter ."""
import numpy as np
from pymavlink import DFReader


def read_ekf_pos(path, core=0):
    """Return (time_us, p_ned) arrays from XKF1 rows of one EKF core."""
    log = DFReader.DFReader_binary(str(path))
    t, p = [], []
    while True:
        m = log.recv_match(type="XKF1")
        if m is None:
            break
        if getattr(m, "C", 0) != core:
            continue
        t.append(m.TimeUS)
        p.append([m.PN, m.PE, m.PD])
    return np.asarray(t, float), np.asarray(p, float)


def read_indi_health(path):
    """Return the INDI health time series from the INDI dataflash
    message written by AC_CustomControl_INDI::update() . Keys map to arrays over time:
        time_us                              [n]
        domega_pred, domega_meas   (rad/s^2) [n,3]  predicted vs filtered accel
        u_act                                [n,3]  filtered actuator-state est
        du                                   [n,3]  INDI torque increment
        sat                                  [n]    saturation flag (0/1)
    """
    log = DFReader.DFReader_binary(str(path))
    t, pred, meas, uact, du, sat = [], [], [], [], [], []
    while True:
        m = log.recv_match(type="INDI")
        if m is None:
            break
        t.append(m.TimeUS)
        pred.append([m.Px, m.Py, m.Pz])
        meas.append([m.Mx, m.My, m.Mz])
        uact.append([m.Ax, m.Ay, m.Az])
        du.append([m.Dx, m.Dy, m.Dz])
        sat.append(m.S)
    return {
        "time_us": np.asarray(t, float),
        "domega_pred": np.asarray(pred, float),
        "domega_meas": np.asarray(meas, float),
        "u_act": np.asarray(uact, float),
        "du": np.asarray(du, float),
        "sat": np.asarray(sat, int),
    }


def read_imu_gyro(path, instance=0):
    """Return (time_us, gyro_rad_s[n,3]) from the IMU dataflash message (GyrX/
    GyrY/GyrZ, body rates rad/s) for one IMU instance. Unlike the RATE message
    (which logs at ~10 Hz and aliases the rate-loop buzz into a near-constant
    garbage value), IMU logs at ~50 Hz+ and is the trustworthy source for
    detecting inner-loop limit-cycle buzz on roll/pitch."""
    log = DFReader.DFReader_binary(str(path))
    t, g = [], []
    while True:
        m = log.recv_match(type="IMU")
        if m is None:
            break
        if getattr(m, "I", 0) != instance:
            continue
        t.append(m.TimeUS)
        g.append([m.GyrX, m.GyrY, m.GyrZ])
    return np.asarray(t, float), np.asarray(g, float)


def read_outer_health(path):
    """Return the flatness outer loop INDI outer-loop health time series from the INDB
    dataflash message written by AC_CustomControl_INDI::update() .
    Keys map to arrays over time:
        time_us                    [n]
        ref_p              (m,NED) [n,3]  DDS flat-reference position
        meas_p             (m,NED) [n,3]  measured (AHRS) position
        t_cmd              (N)     [n]    outer-loop collective thrust command
        fallback                   [n]    1 = stock outer loop ran this tick
                                          (DDS ref disabled/stale/absent)
    """
    log = DFReader.DFReader_binary(str(path))
    t, refp, measp, tc, fb = [], [], [], [], []
    while True:
        m = log.recv_match(type="INDB")
        if m is None:
            break
        t.append(m.TimeUS)
        refp.append([m.RPx, m.RPy, m.RPz])
        measp.append([m.Px, m.Py, m.Pz])
        tc.append(m.Tc)
        fb.append(m.FB)
    return {
        "time_us": np.asarray(t, float),
        "ref_p": np.asarray(refp, float),
        "meas_p": np.asarray(measp, float),
        "t_cmd": np.asarray(tc, float),
        "fallback": np.asarray(fb, int),
    }


def read_indc_health(path):
    """Return the measured-RPM feedback measured-RPM health time series from the INDC
    dataflash message written by AC_CustomControl_INDI::update() . Keys map to arrays over time:
        time_us              [n]
        omega      (rad/s)   [n,4]  per-motor measured rotor speed
        omega_dot  (rad/s^2) [n,4]  per-motor measured angular accel
        u_act                [n,3]  reconstructed normalized actuator torque
        fallback             [n]    1 = previous-command fallback this tick
    """
    log = DFReader.DFReader_binary(str(path))
    t, om, od, ua, fb = [], [], [], [], []
    while True:
        m = log.recv_match(type="INDC")
        if m is None:
            break
        t.append(m.TimeUS)
        om.append([m.O0, m.O1, m.O2, m.O3])
        od.append([m.D0, m.D1, m.D2, m.D3])
        ua.append([m.Ux, m.Uy, m.Uz])
        fb.append(m.FB)
    return {
        "time_us": np.asarray(t, float),
        "omega": np.asarray(om, float),
        "omega_dot": np.asarray(od, float),
        "u_act": np.asarray(ua, float),
        "fallback": np.asarray(fb, int),
    }


def read_indr_health(path):
    """Return the rotor-space allocation time series from the INDR dataflash
    message written by AC_CustomControl_INDI::update(). Keys map to arrays:
        time_us        [n]
        t_cmd          [n,4]  per-motor normalized thrust command (Omega^2/Omega_max^2)
        actuator       [n,4]  per-motor actuator demand from the speed loop
        saturation     [n]    0 none, 1 yaw shed, 2 collective shift,
                              3 tilt scaled, 4 clipped
        rotor_mode     [n]    1 = rotor path drove the motors this tick
    Command fields are zero on ticks where rotor_mode is 0.
    """
    log = DFReader.DFReader_binary(str(path))
    t, tc, act, sl, rm = [], [], [], [], []
    while True:
        m = log.recv_match(type="INDR")
        if m is None:
            break
        t.append(m.TimeUS)
        tc.append([m.T0, m.T1, m.T2, m.T3])
        act.append([m.A0, m.A1, m.A2, m.A3])
        sl.append(m.SL)
        rm.append(m.RM)
    return {
        "time_us": np.asarray(t, float),
        "t_cmd": np.asarray(tc, float).reshape(-1, 4),
        "actuator": np.asarray(act, float).reshape(-1, 4),
        "saturation": np.asarray(sl, int),
        "rotor_mode": np.asarray(rm, int),
    }
