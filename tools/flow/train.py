"""Teach a small flow-matching model to propose arm ways around things, from the live optimiser's best ways among random boxes.
python3 tools/flow/train.py <seconds> <out.bin> <data.bin>...   Weights: float32, read by src/brain/motion/flow.js"""
import sys, time, json, numpy as np, torch, torch.nn as nn
secs, out, files = float(sys.argv[1]), sys.argv[2], sys.argv[3:]; D = np.concatenate([np.fromfile(f, 'f').reshape(-1, 1030) for f in files]); np.random.seed(0); np.random.shuffle(D)
dev = 'mps' if torch.backends.mps.is_available() else 'cpu'; torch.manual_seed(0); n = len(D); print(n, 'ways', dev)
back = D.copy(); back[:, :10], back[:, 10:20] = D[:, 10:20], D[:, :10]; back[:, 980:] = D[:, 980:].reshape(-1, 5, 10)[:, ::-1].reshape(-1, 50); k = n // 12
test, train = D[:k], np.concatenate([D[k:], back[k:]]); sc = train[:, 980:].std(0) + .02; mu, sd = train[:, :20].mean(0), train[:, :20].std(0) + .05
def prep(A): A = torch.tensor(A.copy(), device=dev); return (A[:, :20] - torch.tensor(mu, device=dev)) / torch.tensor(sd, device=dev), A[:, 20:980], A[:, 980:] / torch.tensor(sc, device=dev)
class Net(nn.Module):
    def __init__(s): super().__init__(); s.see = nn.Linear(960, 128); s.a = nn.Linear(50 + 20 + 128 + 16, 384); s.b = nn.Linear(384, 384); s.c = nn.Linear(384, 384); s.d = nn.Linear(384, 50)
    def forward(s, x, t, p, g, drop=0.):
        f = torch.arange(1, 9, device=x.device) * 1.5708; e = torch.cat([torch.sin(t * f), torch.cos(t * f)], 1); q = nn.functional.dropout(nn.functional.silu(s.see(g)), drop, s.training)
        h = nn.functional.silu(s.a(torch.cat([x, p, q, e], 1))); h = h + nn.functional.silu(s.b(nn.functional.dropout(h, drop, s.training))); h = h + nn.functional.silu(s.c(nn.functional.dropout(h, drop, s.training))); return s.d(h)
net = Net().to(dev); ema = {k: v.detach().clone() for k, v in net.state_dict().items()}; opt = torch.optim.AdamW(net.parameters(), 1.2e-3, weight_decay=.03); P, G, X = prep(train); p, g, x = prep(test); t0 = time.time(); i = 0; best = 9
def loss(P, G, X, drop=0.): z = torch.randn_like(X); t = torch.rand(len(X), 1, device=dev); return ((net(z + (X - z) * t, t, P, G, drop) - (X - z)) ** 2).mean()
while (u := (time.time() - t0) / secs) < 1:
    for q in opt.param_groups: q['lr'] = 1.2e-3 * min(1, i / 300) * (.5 + .5 * np.cos(np.pi * u))
    j = torch.randint(len(X), (512,), device=dev); g_ = G[j]; g_ = g_ * (torch.rand_like(g_) > .03); l = loss(P[j], g_, X[j], .15); opt.zero_grad(); l.backward(); nn.utils.clip_grad_norm_(net.parameters(), 1.); opt.step(); i += 1
    with torch.no_grad():
        for k_, v in net.state_dict().items(): ema[k_].lerp_(v, .002 if i > 500 else .05)
        if i % 1500 == 0:
            now = {k_: v.clone() for k_, v in net.state_dict().items()}; net.load_state_dict(ema); net.eval(); e = np.mean([loss(p, g, x).item() for _ in range(8)]); print(i, 'train %.3f test %.3f' % (l.item(), e), flush=True)
            if e < best: best = e; keep = {k_: v.clone() for k_, v in ema.items()}
            net.load_state_dict(now); net.train()
W = [mu, sd, sc] + [keep[f'{m}.{w}'].cpu().numpy() for m in 'see a b c d'.split() for w in ('weight', 'bias')]; np.concatenate([w.astype('f').ravel() for w in W]).tofile(out); print('best', best, 'steps', i)
