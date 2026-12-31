"""Render validation plots and an offline Japanese report. Run after evaluate_residual_split."""
from pathlib import Path
import csv
import sys
import numpy as np
from scipy.io import loadmat
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

out = Path(sys.argv[1])
plots = out / "plots"
plots.mkdir(exist_ok=True)
preview = "--baseline" in sys.argv
source = out / "baseline14" if preview else out
curves = loadmat(source / "curves.mat", simplify_cells=True)["curves"]
states = "p_x p_y p_z roll pitch yaw v_x v_y v_z w_x w_y w_z".split()
units = ["m", "rad", "m/s", "rad/s"]
colors = ["#192c3d", "#008aa2", "#db5125"]
styles = ["-", "--", ":"]
widths = [1.85, 1.45, 1.65]
labels = ["Logged error", "KL", "LYKL"]
handles = [Line2D([], [], color=c, ls=s, lw=w, label=l)
           for c, s, w, l in zip(colors, styles, widths, labels)]
for c in curves:
    for mode in ["one", "path"]:
        one = mode == "one"
        ix = slice(1, None) if one else slice(0, 501)
        t = c["time"][ix]
        fig, axs = plt.subplots(4, 3, figsize=(16, 11), sharex=True)
        fig.subplots_adjust(left=.07, bottom=.075, right=.98, top=.875, hspace=.46, wspace=.23)
        fig.legend(handles=handles, frameon=False, loc="upper right",
                   bbox_to_anchor=(.99,.98), ncol=3, fontsize=12)
        suffix = "Rolling one-step predictions" if one else "500-step rollout from flight start"
        fig.text(.07,.95,f"Flight {c['id']:03d}    /    {suffix}",size=19,weight="bold",color=colors[0])
        fig.supxlabel("Time from continuous flight start (s)", y=.018)
        for k, ax in enumerate(axs.flat):
            ax.set_title(f"{states[k]}   ({units[k//3]})", loc="left", weight="bold",size=11)
            ax.spines[["top","right","left"]].set_visible(False)
            ax.spines["bottom"].set_color("#afc0c9")
            ax.grid(color="#e1e7eb",lw=.7)
            ax.tick_params(length=0,pad=5)
            ax.set_xlim(0,40 if one else 12.5)
            if not one:
                ax.set_xticks(np.arange(0,12.6,2.5))
        subtitle = fig.text(.07,.913,"",size=12,color="#416175")
        for key in (k for k in c if k.startswith("rho")):
            if "--only-final" in sys.argv and key.endswith("_14"):
                continue
            rho, limit = key[3:].split("_")
            subtitle.set_text(f"LYKL   ρ = 0.{rho}    /    iteration limit {limit}    /    Δt = 25 ms")
            arrays = [c["truth"][:,ix], c["KL"][mode], c[key][mode]]
            for k, ax in enumerate(axs.flat):
                for old in list(ax.lines):
                    old.remove()
                for a, color, style, width in zip(arrays,colors,styles,widths):
                    ax.plot(t,a[k],color=color,ls=style,lw=width)
                ax.relim()
                ax.autoscale_view(scalex=False)
            fig.savefig(plots / f"{key}_{c['id']:03d}_{mode}.png",dpi=132)
        plt.close(fig)

if preview:
    sys.exit(0)

def read(file):
    with open(out / file, encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))

rows = read("rmse_pooled.csv")
cert = read("certificates.csv")
def title(key):
    return "KL" if key=="KL" else "ρ = 0."+key[3:6]+" ・ "+key[7:]+"回上限"

def table(header, data):
    return "<div><table><thead><tr>"+"".join(f"<th>{v}</th>" for v in header)+"</tr></thead><tbody>"+"".join(
        "<tr>"+"".join(f"<td>{v}</td>" for v in line)+"</tr>" for line in data)+"</tbody></table></div>"

html = """<!doctype html><html lang="ja"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>追従誤差の予測検証</title>
<style>
body{font-family:system-ui,sans-serif;max-width:1190px;margin:auto;padding:32px 4%;color:#192c3d;background:#fafcfd}
h2{margin:2em 0 .4em;color:#106572}p{line-height:1.85}div{overflow:auto}
table{border-collapse:collapse;background:white;font-variant-numeric:tabular-nums;font-size:14px;width:100%}
td,th{white-space:nowrap;text-align:right;padding:8px;border-bottom:1px solid #e1e7eb}
th{background:#193749;color:white}td:first-child,th:first-child{text-align:left}
tr:hover{background:#edf6fa}b,a{color:#007782}a{display:inline-block;padding:4px 7px}
details{margin:12px 0;padding:10px;background:white}summary{cursor:pointer;font-weight:600}
img{width:100%}small{color:#416175}section{break-inside:avoid}
</style><body>
<small>KOOPMAN　 /　シミュレーションログ　 /　学習 001–012　 /　検証 013–015</small>
<h1>追従誤差の予測精度</h1>
<p>25 ms 間隔。全15本のフライト中の Δu は完全一致。未学習の軌道での検証であり、新しい励起入力への汎化は未確認。
各軌道の連続1,600点を使用し、孤立した1点は除外。正規化は学習19,188組の開始状態と入力のRMSを使用。</p>
<p>開始点のみをリフトし、以後はログの Δu と予測した25次元状態を再帰的に使用。角度の残差は ±π に折り返す。
各軌道の有効な開始点をすべて集計したRMSE。各行の最小値を<b>太字</b>で表示。</p>
<a href="rmse_all.csv">ファイル別・全体 CSV</a> <a href="certificates.csv">制約の検算 CSV</a>
<a href="validation.mat">モデルと予測結果 MAT</a><a href="#plots">予測グラフ</a>"""
fields=list(rows[0])[4:]
for h in (1,10,50,100,500):
    block=[r for r in rows if int(r["steps"])==h]
    html+=f'<section><h2>{h} ステップ先　{h*.025:g} 秒</h2><p>開始点 {int(block[0]["starts"]):,} 組</p>'
    data=[]
    for i,f in enumerate(fields):
        vals=[float(r[f]) for r in block]
        data.append([states[i]+" ["+units[i//3]+"]"]+[f"<b>{v:.5g}</b>" if v==min(vals) else f"{v:.5g}" for v in vals])
    html+=table(["状態"]+[title(r["model"]) for r in block],data)+"</section>"
html+="<h2>14回時点からの変化</h2><p>100回上限でRMSEが低下した状態数（全12状態）。</p>"
values={(r["model"],r["steps"]):np.array([float(r[f]) for f in fields]) for r in rows}
html+=table(["ρ","1","10","50","100","500"],[[n/1000]+[int(sum(values[f"rho{n}_100",h]<values[f"rho{n}_14",h])) for h in ["1","10","50","100","500"]] for n in (990,995,999)])
html+="<h2>リアプノフ条件と反復計算</h2><p>正規化座標で検算。M = [ρP, AᵀP; PA, ρP]、D = ρ²P − AᵀPA。M の右下ブロックに関するシュール補行列は D / ρ。最小固有値は別々に計算。</p>"
html+=table(["ρ","上限","反復","収束","最大固有値絶対値","λmin(P)","λmin(M)","λmin(D)","検算残差"],[[r["rho"],r["limit"],r["iterations"],"はい" if int(r["converged"]) else "いいえ"]+[f"{float(r[k]):.7g}" for k in ("radius","minP","minBlock","minDecay","identityError")] for r in cert])
html+='<h2 id="plots">予測グラフ</h2><p>1ステップ予測は毎回ログから開始。500ステップ予測は連続フライトの先頭から12.5秒間。画像をクリックすると原寸で表示。</p>'
for c in curves:
    html+=f"<h3>検証軌道 {c['id']:03d}</h3>"
    for key in (k for k in c if k.startswith("rho")):
        html+=f"<details><summary>{title(key)}</summary>"
        for mode,text in [("one","1ステップ"),("path","500ステップ")]:
            link=f"plots/{key}_{c['id']:03d}_{mode}.png"
            html+=f'<a href="{link}">{text}<img loading="lazy" alt="{text}" src="{link}"></a>'
        html+="</details>"
(out/"report.html").write_text(html+"</body></html>",encoding="utf8")

