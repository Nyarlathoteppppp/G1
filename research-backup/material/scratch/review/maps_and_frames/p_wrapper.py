"""The real mapping process, in which `background` raises an error as soon as a flag file exists. Stands for any uncaught Python error."""
import os, sys
from realtime.runtime import app, map_server
flag = os.environ["RVMF_FLAG"]; right = map_server.MapServer.background
def background(self, now):
    if os.path.exists(flag): os.unlink(flag); raise RuntimeError("some error in the loop")
    return right(self, now)
map_server.MapServer.background = background
sys.exit(app.main(sys.argv[1:]))
