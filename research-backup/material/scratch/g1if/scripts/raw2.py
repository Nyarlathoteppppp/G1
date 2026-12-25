"""usage: raw2.py pub|sub variant ; tries ways to make cyclonedds 11.x match 0.10.2 endpoints"""
import sys, time, importlib.metadata as im
from cyclonedds.domain import Domain, DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.pub import DataWriter
from cyclonedds.sub import DataReader
from cyclonedds.core import Qos, Policy
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
role, var = sys.argv[1:3]; v11 = im.version("cyclonedds").startswith("11")
compat = ""; q = None
if v11 and "compat" in var: compat = "<Compatibility><AllowInvalidTryConstruct>true</AllowInvalidTryConstruct><AllowInvalidExtensibility>true</AllowInvalidExtensibility></Compatibility>"
if v11 and "standards" in var: compat = "<Compatibility><StandardsConformance>lax</StandardsConformance></Compatibility>"
if "noforce" in var: q = Qos(Policy.TypeConsistency.AllowTypeCoercion(ignore_sequence_bounds=True, ignore_string_bounds=True, ignore_member_names=True, prevent_type_widening=False, force_type_validation=False))
if "xcdr1" in var: q = Qos(Policy.DataRepresentation(use_cdrv0_representation=True, use_xcdrv2_representation=False))
xml = f"<CycloneDDS><Domain Id='any'><General><Interfaces><NetworkInterface name='lo'/></Interfaces></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>20</MaxAutoParticipantIndex><Peers><Peer address='127.0.0.1'/></Peers></Discovery>{compat}</Domain></CycloneDDS>"
Domain(3, xml); dp = DomainParticipant(3); tp = Topic(dp, "rt/lowstate", LowState_, qos=q)
if role == "pub":
    w = DataWriter(dp, tp, qos=q); m = unitree_hg_msg_dds__LowState_(); m.tick = 12345; t = time.time()
    while time.time() - t < 5: w.write(m); time.sleep(0.01)
else:
    r = DataReader(dp, tp, qos=q); n = 0; t = time.time(); last = None
    while time.time() - t < 5:
        s = r.take(64); n += len(s); last = s[-1] if s else last; time.sleep(0.02)
    print(f"   sub cyclonedds {im.version('cyclonedds')} variant={var}: samples {n}", "tick", getattr(last, "tick", None), "motors", len(last.motor_state) if last else None)
