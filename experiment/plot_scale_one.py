"""Run after analyze_scale_one in MATLAB R2024b."""
from pathlib import Path
import csv
import numpy as np
import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

root = Path(__file__).resolve().parents[1] / "results" / "disturbance_scale1"
figures = root / "figures"
figures.mkdir(exist_ok=True)
names = ["HL", "KMEC", "LKMEC"]
colors = ["#2258ad", "#cc4014", "#008155"]
runs = [np.loadtxt(root / (name+".csv"), delimiter=",", skiprows=1) for name in names]
common = min(map(len,runs))
for data in runs:
    np.testing.assert_allclose(data[:,18:22], runs[0][:len(data),18:22])
    np.testing.assert_allclose(data[:,10:14]+data[:,18:22],data[:,22:],atol=1e-10)
    np.testing.assert_allclose(data[:,4:7],runs[0][:len(data),4:7])
assert not runs[0][:,14:18].any()
with (root/"RMSE.csv").open() as f:
    for row in csv.DictReader(f):
        d = runs[names.index(row["method"])][:int(row["samples"])]
        np.testing.assert_allclose(np.linalg.norm(d[:,1:4]-d[:,4:7])/np.sqrt(len(d)),float(row["rmse3d_m"]))
mpl.rcParams.update({"font.size":11,"pdf.fonttype":42,"axes.axisbelow":True,"grid.alpha":.32})
with PdfPages(root/"scale1_figures.pdf") as book:
    def save(name):
        fig.savefig(figures/(name+".pdf"),bbox_inches="tight",pad_inches=.05)
        book.savefig(fig,bbox_inches="tight",pad_inches=.05)
        plt.close(fig)

    for dim in [3,2]:
        fig=plt.figure(figsize=(4.6,4.6))
        ax=fig.add_subplot(projection="3d" if dim==3 else None)
        ax.plot(*runs[0][:,4:4+dim].T,"--",color=".22",lw=1.4,label="Reference")
        for name,data,color in zip(names,runs,colors):
            ax.plot(*data[:,1:1+dim].T,color=color,lw=1.6 if name=="HL" else 1.1,
                    ls=":" if name=="LKMEC" else "-",label=name)
        ax.plot(*runs[1][-1,1:1+dim],"o",color=colors[1],ms=5)
        ax.set(xlim=(-1.15,1.15),ylim=(-1.15,1.15),xlabel="x [m]",ylabel="y [m]")
        if dim==3:
            ax.set(zlim=(.9,1.1),zlabel="z [m]",zticks=[.9,1,1.1])
            ax.set_box_aspect((1,1,.56))
            ax.view_init(26,-56)
        else:
            ax.set_aspect("equal")
        ax.grid()
        fig.legend(loc="lower center",ncol=2,frameon=False)
        fig.subplots_adjust(bottom=.22,top=.98)
        save("trajectory_3d" if dim==3 else "trajectory_xy")

    for j,key in enumerate(["thrust","roll","pitch","yaw"]):
        unit="N" if j==0 else "N m"
        bounds=[(-1,10),(-.8,.8),(-.8,.8),(-.16,.16)][j]
        full=[(-3,30),(-15,90),(-4,16),(-30,6)][j]
        fig,axes=plt.subplots(3,2,figsize=(8.4,4.75),sharex="col",sharey="col",
                              gridspec_kw={"width_ratios":[1.9,1]})
        for i,(name,data) in enumerate(zip(names,runs)):
            t=data[:,0]-data[0,0]
            for col,ax in enumerate(axes[i]):
                ax.plot(t,data[:,10+j],color="#1659ae",lw=1.05,label=r"Input $u$")
                ax.plot(t,data[:,14+j],color="#bc3509",ls="--",lw=1.1,label=r"Compensation $\Delta u$")
                ax.set_xlim((0,3) if col else (0,40))
                ax.set_ylim(full if col else bounds)
                ax.grid()
                if not col:
                    ax.set_ylabel(name,fontsize=11)
                if i==1 and col:
                    ax.scatter([t[-1]]*2,data[-1,[10+j,14+j]],s=13,c=["#1659ae","#bc3509"],zorder=4)
        axes[0,0].set_title("Flight interval (expanded vertical scale)",fontsize=11)
        axes[0,1].set_title("First 3 s (full amplitude)",fontsize=11)
        fig.legend(*axes[0,0].get_legend_handles_labels(),ncol=2,frameon=False,
                   loc="upper center",bbox_to_anchor=(.61,1))
        fig.text(.02,.953,key.capitalize()+(" torque" if j else "")+" ["+unit+"]",weight="bold")
        fig.supxlabel("Time from flight-phase start [s]",fontsize=11,y=.012)
        fig.subplots_adjust(left=.12,right=.98,bottom=.135,top=.83,hspace=.19,wspace=.2)
        save("input_"+key)
