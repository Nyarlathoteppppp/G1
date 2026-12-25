"""Print the QoS that remote endpoints declare, read from the DDS built-in topics (no user topic is joined)."""
import sys, time
from cyclonedds.domain import DomainParticipant, Domain
from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsPublication, BuiltinTopicDcpsSubscription
from cyclonedds.core import Qos
sys.path.insert(0, "/home/user/ref/unitreerobotics/unitree_sdk2_python")
from unitree_sdk2py.core.channel_config import ChannelConfigHasInterface as X
dom = Domain(int(sys.argv[2]), X.replace("$__IF_NAME__$", sys.argv[1]).replace("/tmp/cdds.LOG", "/dev/null")); dp = DomainParticipant(int(sys.argv[2]))
R = {"writer": BuiltinDataReader(dp, BuiltinTopicDcpsPublication), "reader": BuiltinDataReader(dp, BuiltinTopicDcpsSubscription)}
t0 = time.time(); seen = set()
while time.time() - t0 < float(sys.argv[3]):
    for kind, r in R.items():
        for s in r.take(N=50):
            if not hasattr(s, "topic_name") or s.participant_key == dp.guid or s.key in seen: continue
            seen.add(s.key); print(f"{sys.argv[4]:22s} {kind:6s} {s.topic_name:26s} {s.type_name.split('::')[-1]:12s}", " ".join(str(p).replace("Policy.", "") for p in s.qos if any(k in str(p) for k in ("Reliability", "History", "Durability.", "ResourceLimits", "Deadline", "Liveliness"))), flush=True)
    time.sleep(.05)
