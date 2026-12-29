"""Cut "All The Fight Left" by HoliznaCC0 to the 15 second video: music_15s.wav.

    pip install numpy scipy soundfile        (and ffmpeg)
    python make_music_15s.py                 downloads the track if music_15s_original.mp3 is not here

The track is CC0, so no credit is needed: see MUSIC.md. 120 beats a minute, bars start at odd seconds of the video:
0-3 quiet start, 3-7 groove, 7-9 breakdown and rise, 9-13 everything, 13 last note on the end card.
The low hits, the rise and the swoosh into each zoom are made here, everything else is from the track.
"""
import os,subprocess
import numpy as np,soundfile as sf
from scipy.signal import butter,sosfiltfilt,fftconvolve
os.chdir(os.path.dirname(os.path.abspath(__file__))); S=48000; SRC='music_15s_original.mp3'
if not os.path.exists(SRC): subprocess.run(['curl','-sfL','-o',SRC,'https://freemusicarchive.org/track/all-the-fight-left/stream/'],check=True)
def load(f): return np.frombuffer(subprocess.run(['ffmpeg','-v','error','-i',f,'-ac','2','-ar',str(S),'-f','f32le','-'],capture_output=True,check=True).stdout,'<f4').reshape(-1,2)
F=int(.006*S)
CUT={'music_15s':dict(i=SRC,o=1.0,intro=6,groove=21,brk=23,full=25)}       # seconds in the track where each part comes from
def onset(x,t,w=.035):
    """nearest hard attack in the lows and mids around t"""
    a=int((t-w)*S); b=int((t+w)*S); y=x[max(0,a-480):b+480].mean(1); e=np.convolve(y*y,np.ones(240)/240,'same'); d=np.log(e[480:]+1e-6)-np.log(e[:-480]+1e-6); d=d[:max(1,b-a)]
    return max(0,a-480)/S+(np.argmax(d)+480)/S-.004
def make(name,c):
    x=load(c['i']).astype(float); x/=np.percentile(np.abs(x),99.9); out=np.zeros((15*S,2)); log=[]
    def seg(at,start,n,gain=(0,0),low=None):
        s=onset(x,start) if low is None and start%2==c['o']%2 else start
        if abs(s-start)>.04: s=start
        log.append((at,round(s-start,3))); N=int(n*S)+F; a=int(s*S)-F; y=x[max(0,a):a+N+F].copy()
        if a<0: y=np.vstack([np.zeros((-a,2)),y])
        if low: y=sosfiltfilt(butter(2,low,fs=S,output='sos'),y,axis=0)
        y*=(10**(np.linspace(*gain,len(y))/20))[:,None]; y[:F]*=np.linspace(0,1,F)[:,None]; y[-F:]*=np.linspace(1,0,F)[:,None]; i=int(at*S)-F
        if i<0: y,i=y[-i:],0
        e=min(len(out),i+len(y)); out[i:e]+=y[:e-i]
    rm=lambda t,n: 20*np.log10(np.sqrt((x[int(t*S):int((t+n)*S)]**2).mean())); full=rm(c['full'],4)
    lev=lambda t,n,want: full+want-rm(t,n)                       # level each part against the full part, so it builds
    g=lev(c['intro'],3,-9); seg(0,c['intro'],3,(g-3,g+3)); g=lev(c['groove'],4,-3); seg(3,c['groove'],4,(g,g)); g=lev(c['brk'],2,-6); seg(7,c['brk'],2,(g-1,g+2),700 if c['brk']<200 else None)
    seg(9,c['full'],4)
    s=onset(x,c['full']); h=x[int(s*S):int((s+.45)*S)].copy(); h*=np.minimum(1,np.linspace(4,0,len(h)))[:,None]      # last hit: the first beat of the full part, ringing out
    t=np.arange(int(2*S))/S; ir=np.random.default_rng(2).standard_normal((len(t),2))*np.exp(-t/.7)[:,None]; ir=sosfiltfilt(butter(1,[120,6000],'band',fs=S,output='sos'),ir,axis=0)
    w=np.stack([fftconvolve(h[:,k],ir[:,k])[:2*S] for k in (0,1)],1); w*=.5*np.abs(h).max()/np.abs(w).max(); i=13*S; out[i:i+len(h)]+=h; out[i:]+=w[:len(out)-i]
    def hit(at,g): t=np.arange(int(1.6*S))/S; y=np.sin(2*np.pi*(38*t+34*.09*(1-np.exp(-t/.09))))*np.exp(-t/.45)*np.minimum(1,t/.004)*g; i=int(at*S); e=min(len(out),i+len(y)); out[i:e]+=y[:e-i,None]
    def noise(a,b,g,shape):
        n=int((b-a)*S); r=np.random.default_rng(int(a*10)).standard_normal((n,2)); u=np.linspace(0,1,n)[:,None]
        lo,hi=(sosfiltfilt(butter(2,f,'band',fs=S,output='sos'),r,axis=0) for f in ([300,1500],[2000,9000])); y=(lo/lo.std()*(1-u)+hi/hi.std()*u)*shape(u); out[int(a*S):int(a*S)+n]+=g*y/np.abs(y).max()
    for a,g in ((0,.4),(3,.45),(9,.5),(13,.5)): hit(a,g)
    noise(7.2,9,.24,lambda u:u**2.5)
    for a,b in ((1.9,3),(3.9,5),(5.9,7),(12.15,13)): noise(a,b,.13,lambda u:np.sin(np.pi*u**1.6)**2)             # soft swoosh into each zoom
    out[-int(.5*S):]*=np.linspace(1,0,int(.5*S))[:,None]
    sf.write(name+'_raw.wav',out/np.abs(out).max()*.8,S,subtype='PCM_24')
    r=subprocess.run(['ffmpeg','-hide_banner','-i',name+'_raw.wav','-af','loudnorm=print_format=summary','-f','null','-'],capture_output=True,text=True).stderr
    L=float(next(l for l in r.splitlines() if 'Input Integrated' in l).split()[2]); subprocess.run(['ffmpeg','-v','error','-y','-i',name+'_raw.wav','-af',f'volume={-14-L}dB,alimiter=limit=0.84:level=false',name+'.wav'],check=True)
    y=sf.read(name+'.wav')[0]; print(name,'joins',log,'len',len(y)/S,'peak',round(np.abs(y).max(),2)); print('  half-second level',[round(20*np.log10(np.sqrt((y[int(k*S/2):int((k+1)*S/2)]**2).mean())+1e-9)) for k in range(30)])
    r=subprocess.run(['ffmpeg','-hide_banner','-i',name+'.wav','-af','ebur128','-f','null','-'],capture_output=True,text=True).stderr; print('  ',[l.strip() for l in r.splitlines() if ' I: ' in l][-1:])
for n,c in CUT.items(): make(n,c)
os.remove('music_15s_raw.wav')
