from pathlib import Path
R=Path("/home/user/G1/realtime")
def sub(f, pairs):
    p=R/f; s=p.read_text()
    for a,b in pairs:
        assert s.count(a)==1,(f,s.count(a),a[:80]); s=s.replace(a,b)
    p.write_text(s)
sub("tests/test_g1_adapter.py",[
('''def test_probe_statistics_survive_a_bad_message():
''','''def test_probe_statistics_survive_a_bad_message(monkeypatch):
    monkeypatch.setattr(dds, "types", dict)     # only needed for the comparison with discovered publishers
'''),
('''def command_input(prefix, rate_limit=False):
''','''def command_input(prefix):
''')])
sub("g1_adapter/messages.py",[
('''    rel = p[cfg.time_field].astype(np.float64) * cfg.time_scale
    with np.errstate(invalid="ignore", over="ignore"):
''','''    with np.errstate(invalid="ignore", over="ignore"):
        rel = p[cfg.time_field].astype(np.float64) * cfg.time_scale
''')])
