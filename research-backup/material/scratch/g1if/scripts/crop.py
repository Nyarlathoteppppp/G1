import sys, struct, zlib
# minimal: report PNG size only
b = open(sys.argv[1], "rb").read(); print(struct.unpack(">II", b[16:24]))
