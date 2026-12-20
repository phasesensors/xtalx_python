# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import argparse

import xtalx.p_sensor


def main(args):
    dev = xtalx.p_sensor.find_one_xtihr(serial_number=args.serial_number)
    if dev is None:
        raise Exception('No sensor found.')
    x = xtalx.p_sensor.make_xtihr(dev)

    # Get the current settings.
    sample_interval_ms = x.get_sample_interval_ms()
    t_alpha, p_alpha   = x.get_iir_alpha_shift()
    lhp_pid_params     = x.get_lhp_pid_params()
    print('Current settings:')
    print('Sample Interval: %u ms' % sample_interval_ms)
    print('  T Alpha Shift: %u' % t_alpha)
    print('  P Alpha Shift: %u' % p_alpha)
    print('       Setpoint: %.12f Hz' % lhp_pid_params.lhp_setpoint_hz)
    print('             kP: %.12f Hz' % lhp_pid_params.lhp_pid_kp)
    print('             kI: %.12f Hz' % lhp_pid_params.lhp_pid_ki)
    print('             kD: %.12f Hz' % lhp_pid_params.lhp_pid_kd)
    print('       PID Type: %s' % lhp_pid_params.lhp_pid_type)
    if args.get_only:
        return

    if args.sample_interval_ms is not None:
        x.set_sample_interval_ms(args.sample_interval_ms)

    if (args.t_alpha_shift, args.p_alpha_shift) != (None, None):
        if args.t_alpha_shift is not None:
            t_alpha = args.t_alpha_shift
        if args.p_alpha_shift is not None:
            p_alpha = args.p_alpha_shift
        x.set_iir_alpha_shift(t_alpha, p_alpha)

    if (args.setpoint_hz, args.p, args.i, args.d, args.pid_type) != (
            None, None, None, None, None):
        setpoint_hz = args.setpoint_hz
        kP          = args.p
        kI          = args.i
        kD          = args.d
        pid_type    = args.pid_type
        if setpoint_hz is None:
            setpoint_hz = lhp_pid_params.lhp_setpoint_hz
        if kP is None:
            kP = lhp_pid_params.lhp_pid_kp
        if kI is None:
            kI = lhp_pid_params.lhp_pid_ki
        if kD is None:
            kD = lhp_pid_params.lhp_pid_kd
        if pid_type is None:
            pid_type = lhp_pid_params.lhp_pid_type
        x.set_lhp_pid_params(setpoint_hz, pid_type, kP, kI, kD)

    if args.save_params:
        x.save_params()


def _main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--serial-number', '-s')
    parser.add_argument('--get-only', action='store_true')
    parser.add_argument('--sample-interval-ms', type=int)
    parser.add_argument('--t-alpha-shift', type=int)
    parser.add_argument('--p-alpha-shift', type=int)
    parser.add_argument('--setpoint-hz', type=float)
    parser.add_argument('-p', type=float)
    parser.add_argument('-i', type=float)
    parser.add_argument('-d', type=float)
    parser.add_argument('--pid-type', type=int)

    parser.add_argument('--save-params', action='store_true')

    try:
        main(parser.parse_args())
    except KeyboardInterrupt:
        print()


if __name__ == '__main__':
    _main()
