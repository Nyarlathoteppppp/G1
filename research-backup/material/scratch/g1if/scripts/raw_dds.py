"""raw cyclonedds test with explicit XML; usage: raw_dds.py pub|sub logfile xmlmode"""
import sys, time, os
from cyclonedds.domain import Domain, DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.pub import DataWriter
from cyclonedds.sub import DataReader
from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsParticipant, BuiltinTopicDcpsSubscription, BuiltinTopicDcpsPublication
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
role, log, mode = sys.argv[1:4]
peers = {"plain": "", "peers": "<Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>20</MaxAutoParticipantIndex><Peers><Peer address='127.0.0.1'/></Peers></Discovery>"}[mode]
xml = f"<CycloneDDS><Domain Id='any'><General><Interfaces><NetworkInterface name='lo'/></Interfaces></General>{peers}<Tracing><Verbosity>finest</Verbosity><OutputFile>{log}</OutputFile></Tracing></Domain></CycloneDDS>"
dom = Domain(3, xml); dp = DomainParticipant(3); tp = Topic(dp, "rt/lowstate", LowState_)
if role == "pub":
    w = DataWriter(dp, tp); m = unitree_hg_msg_dds__LowState_(); t = time.time()
    while time.time() - t < 6: w.write(m); time.sleep(0.01)
    print("pub matched readers:", len(w.get_matched_subscriptions()))
else:
    r = DataReader(dp, tp); n = 0; t = time.time()
    while time.time() - t < 6: n += len(r.take(64)); time.sleep(0.02)
    b = BuiltinDataReader(dp, BuiltinTopicDcpsParticipant); print("participants seen:", len(b.take(50)), "matched writers:", len(r.get_matched_publications()), "samples:", n)
