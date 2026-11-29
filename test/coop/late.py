# SPDX-License-Identifier: MIT
"""A third sandbox joining a session that has started is refused, and told it came late (no catch-up yet)."""

def run(coop):
    s = coop.Session.launch(name='late', scene='track', players=2)
    s.step(30)
    late = s.join_late()
    session = coop.until(lambda: late.state()['session'], lambda s: s['state'] != 'joining',
                         'the late joiner should hear back')
    coop.check(session['state'] == 'refused' and 'late' in session['report'], 'it should be refused as late: %s' % session)
    s.step(10)  # the others play on
    s.expect_sync()
