from model import design, replay, TIME
from plotting import panels, plt

axes = panels('Electric traction  /  One metre initial offset', ['Position (m)', 'Speed (m/s)', 'Current (A)'])
control = design()
for name, offset, closed in [('Nominal',0,False), ('Open loop',-1,False), ('TVLQR',-1,True)]:
    data = replay(control, offset, closed)
    print(name, 'final x, v, peak |I|', *data[:2,-1], max(abs(data[2])))
    for ax, y in zip(axes,data):
        ax.plot(TIME, y, label=name, linestyle='--' if closed else '-')
axes[0].legend()
plt.savefig('assets/result.png', dpi=150)
