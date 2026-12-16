"""Bounded current-port output policy for the WTRTK-982/4G receive path.

Commands follow the supplied N4 manual sections7 and8.1. They neither change
other ports nor save settings, baud rates, rover mode, or CORS credentials.
"""
# The live UNILOGLIST showed these extra outputs on the forwarded COM2.
# RTCM output is separate from incoming corrections. Keep GGA/RMC for the
# network correction client and native UNIHEADINGA for fixed heading quality.
UNNEEDED_OUTPUTS = (
    'GNGSV', 'GPGSA', 'RTCM1006', 'RTCM1033', 'RTCM1074',
    'RTCM1124', 'RTCM1084', 'RTCM1094', 'BASEINFOA', 'ADRNAVA',
    'AGRICA', 'GPHPR', 'GNGGA',
)


def startup_requests(rate_hz, profile='minimal'):
    if rate_hz not in (1., 2., 5., 10., 20.):
        raise ValueError('Unsupported GNSS output rate')
    period = format(1. / rate_hz, '.6g')
    if profile == 'receiver_defaults':
        return ('VERSIONA', 'GPGGA '+period, 'GPHPR '+period,
                'UNIHEADINGA '+period)
    if profile != 'minimal':
        raise ValueError('Unknown GNSS output profile')
    return tuple('UNLOG '+name for name in UNNEEDED_OUTPUTS) + (
        'VERSIONA', 'GPGGA '+period, 'GPRMC 1', 'UNIHEADINGA '+period,
    )
