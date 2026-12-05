"""(autolite_mod copy: automod_data.) snapshot.py <device.json> <train dir> <out.npz> <names...>: the named streams of every stretch, float32, for a remote fit."""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import automod_data as D
dev, folder, out, *names = sys.argv[1:]
s = D.streams(dev, folder, names)
n = len(s[names[0]])
np.savez(out, count=n, **{f"{k}/{i}": s[k][i] for k in names for i in range(n)})
