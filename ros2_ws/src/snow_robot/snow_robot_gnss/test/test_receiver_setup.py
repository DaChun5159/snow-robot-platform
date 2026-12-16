import pytest
from snow_robot_gnss.receiver_setup import startup_requests, UNNEEDED_OUTPUTS


def test_minimal_keeps_position_native_quality_and_caster_gga():
    requests = startup_requests(10.)
    assert requests[-4:] == ('VERSIONA', 'GPGGA 0.1', 'GPRMC 1', 'UNIHEADINGA 0.1')
    assert set(x[6:] for x in requests if x.startswith('UNLOG ')) == set(UNNEEDED_OUTPUTS)


def test_never_issues_global_port_reset_save_baud_or_credentials():
    for request in startup_requests(10.):
        assert not request.startswith(('FRESET', 'SAVECONFIG', 'CONFIG ', 'MODE ', 'UNLOG COM'))
        assert request != 'UNLOG'
        if request.startswith('UNLOG '):
            assert len(request.split()) == 2
            assert request.split()[1] in UNNEEDED_OUTPUTS
    assert 'UNLOG GPGGA' not in startup_requests(10.)
    assert 'UNLOG GPRMC' not in startup_requests(10.)
    assert 'UNLOG UNIHEADINGA' not in startup_requests(10.)


@pytest.mark.parametrize('rate', [1.,2.,5.,10.,20.])
def test_supported_rate_changes_only_period(rate):
    assert 'GPGGA '+format(1./rate,'.6g') in startup_requests(rate)


@pytest.mark.parametrize('rate', [0.,-1.,3.,float('nan'),float('inf')])
def test_invalid_rates_are_rejected(rate):
    with pytest.raises(ValueError):startup_requests(rate)


def test_explicit_receiver_defaults_profile_retains_original_requests():
    assert startup_requests(10., 'receiver_defaults') == ('VERSIONA','GPGGA 0.1','GPHPR 0.1','UNIHEADINGA 0.1')
    with pytest.raises(ValueError):startup_requests(10., 'typo')
