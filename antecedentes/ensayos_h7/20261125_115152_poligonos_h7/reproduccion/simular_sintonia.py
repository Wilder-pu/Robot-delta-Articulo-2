import json,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path.cwd()))
from pruebas.probar_cascada import Banco

ajustes=json.loads(Path('datos/cascada.json').read_text())
suave=ajustes['params']
perfiles={
    'suave':suave,
    'imu_moderada':{**suave,'sigma_a':.6,'wp':8.},
    'imu_atenuada':{**suave,'sigma_a':1.5,'wp':12.},
    'imu_atenuada_wv':{**suave,'sigma_a':1.5,'wp':18.,'wv':.7},
    'encoders':{**suave,'usar_imu':False,'wp':12.},
    'retardo_motor':{**suave,'sigma_a':1.5,'wp':12.,'tau_i':.015},
}
centro=np.array([0.,0.,-338.1376289])
tramo=1.875*100/90
vertices=np.array([[0,0],[100,0],[0,0],[0,-100],[0,0]],float)

def medir(param, fn, seed):
    banco=Banco(params=param,ruido=.75,semilla=seed)
    banco.hw.ganancias(ajustes['ganancias'])
    banco.cas.fijar_vlim(banco.hw,ajustes['ganancias']['vmax'])
    planta=banco.imu.planta
    planta.wn=2*np.pi*fn
    planta.ruido=.55
    planta.rng=np.random.default_rng(seed)
    destino=banco.cas.articulares(centro,np.zeros(3))[0]
    for q in np.linspace(np.zeros(3),destino,26)[1:]:
        banco.hw.enviar_ref(q,[0]*3,500)
        banco.emu._avanzar(.6)
    banco.cas.arrancar(banco.hw)
    banco.correr(banco.punto(centro),.70)
    t0=banco.emu.t
    filas=[]
    huecos=banco.hw.rvacios
    while banco.emu.t-t0 < 4*tramo+.6:
        if banco.cas.toca_enviar():
            t=banco.emu.t-t0
            u=(t+banco.dt*np.arange(banco.N))/tramo
            k=np.clip(u.astype(int),0,len(vertices)-2)
            u=np.clip(u-k,0,1)
            d=vertices[k+1]-vertices[k]
            p=np.tile(centro,(banco.N,1)); v=np.zeros_like(p); a=np.zeros_like(p)
            p[:,:2]+=vertices[k]+d*(10*u**3-15*u**4+6*u**5)[:,None]
            v[:,:2]=d*(30*u**2-60*u**3+30*u**4)[:,None]/tramo
            a[:,:2]=d*(60*u-180*u**2+120*u**3)[:,None]/tramo**2
            r=banco.cas.paso(banco.hw,p,v,a)
            filas.append([t,*list(r['P_enc']-p[0]),*list(planta.a),r['mpc_ms']])
            if banco.hw.paro_seg or banco.cas.alarma:
                raise RuntimeError(banco.cas.alarma)
        banco.emu._avanzar(.01)
    f=np.array(filas)
    t=np.arange(.10,4*tramo-.10,.02)
    a=np.column_stack([np.interp(t,f[:,0],f[:,j]) for j in (4,5,6)])
    w=np.hanning(len(t))
    h=np.fft.rfftfreq(len(t),.02)
    s=np.fft.rfft((a-a.mean(0))*w[:,None],axis=0)
    s[(h<4)|(h>24)]=0
    ac=np.fft.irfft(s,n=len(t),axis=0)
    e=np.linalg.norm(f[(f[:,0]>.10)&(f[:,0]<4*tramo-.10),1:4],axis=1)
    return dict(error_rms=float(np.sqrt(np.mean(e**2))),error_pico=float(max(e)),
                vibracion=float(np.sqrt(np.mean(np.sum(ac**2,axis=1))/np.mean(w*w))),
                p95_ms=float(np.percentile(f[:,7],95)),huecos=banco.hw.rvacios-huecos)

resultados={}
for nombre,param in perfiles.items():
    evaluaciones=[]
    for fn,seed in [(6.,11),(5.,23)]:
        r=medir(param,fn,seed)
        evaluaciones.append(r)
        print(nombre,fn,r,flush=True)
    resultados[nombre]=evaluaciones
    (Path(__file__).resolve().parent / 'barrido_mpc_simulado.json').write_text(json.dumps(dict(perfiles=perfiles,resultados=resultados),indent=2))
