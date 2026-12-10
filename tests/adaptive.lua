-- Run with python tests/run_lua.py adaptive.
local damp = require("heli_sling_damp")
local fixed = {
    cable_length_m=2, period_s=2.5, model_gain=.85, model_tau_s=.2, model_delay_s=.08,
    lead_n_deg=37, lead_e_deg=72, feedback_gain_s=.13, max_offset_mps=.16, max_residual_mps2=2,
}

local function close(a,b,tolerance)
    return math.abs(a-b) <= tolerance
end

local function copied(config, fields)
    local result={}
    for k,v in pairs(config) do result[k]=v end
    for k,v in pairs(fields) do result[k]=v end
    return result
end

local adaptive=copied(fixed,{adaptive=1,reference_kg=1,full_kg=5,heavy_gain_s=.04,noise_mps2=.03})
local function run_adaptive(f, count, kg, amplitude, offset, dt)
    dt=dt or .04
    local n,e,ready,rn,re,fault
    local peak=0
    for i=1,count do
        local time=dt*(i+(offset or 0))
        local w=2*math.pi/2.5
        n,e,ready,rn,re,fault=f:update(dt,0,0,amplitude*math.cos(w*time),amplitude*math.sin(w*time),kg)
        assert(not fault, "unexpected fault during a valid sequence")
        assert(n==n and e==e, "nonfinite control")
        peak=math.max(peak,math.sqrt(n*n+e*e))
        assert(peak < adaptive.max_offset_mps+1e-6, "velocity exceeded configured norm limit")
        for _,name in ipairs({"kp","ki","kd"}) do
            local gain=f[name]
            assert(type(gain)=="number" and gain>=0 and gain<math.huge,
                   "missing/nonfinite/negative adaptive coefficient: "..name)
        end
    end
    return peak
end

local function zero_state(f)
    assert(f.kp==0 and f.ki==0 and f.kd==0,"reset left adaptive coefficients behind")
end

for _,bad in ipairs({
    {reference_kg=0}, {full_kg=1}, {full_kg=.8}, {heavy_gain_s=-.01},
    {heavy_gain_s=.14}, {noise_mps2=0},
}) do
    assert(damp.new(copied(adaptive,bad))==nil, "invalid adaptive calibration accepted")
end
local monitor=assert(damp.new(copied(fixed,{adaptive=1,feedback_gain_s=0})))
assert(run_adaptive(monitor,500,nil,.6)==0 and monitor.adapt_state==5, "unconfigured monitoring")
local f=assert(damp.new(adaptive))
assert(run_adaptive(f,5,3,.4)==0 and f.adapt_state==0,"warm-up")
f:reset(); zero_state(f)
assert(run_adaptive(f,500,nil,.6)==0 and f.adapt_state==1,"startup without mass")
assert(run_adaptive(f,500,0,.6)==0 and f.adapt_state==1,"below mass range")
assert(run_adaptive(f,600,3,.6)>1e-4 and f.adapt_state==3,"valid mass and active swing")
local n,e,ready,rn,re,fault=f:update(.04,0,0,.4,.4,nil)
assert(n==0 and e==0 and fault,"loss of previously qualified mass must clear output")
zero_state(f)
assert(run_adaptive(f,1,3,0)==0 and f.adapt_state==0,"new warmup after mass fault")
assert(run_adaptive(f,900,3,.6)>1e-4)
n,e,ready,rn,re,fault=f:update(.31,0,0,.5,.5,3)
assert(n==0 and e==0 and fault,"missed deadline must reset")
zero_state(f)
assert(run_adaptive(f,900,3,.8)>1e-4)
assert(run_adaptive(f,1200,3,0)>=0 and f.adapt_state==2,"decay into quiet mode")
zero_state(f)
-- The lightest and heaviest calibrated mass both count as admissible endpoints.
for _,kg in ipairs({1,5}) do
    f:reset()
    assert(run_adaptive(f,800,kg,.65)>1e-4 and f.adapt_state==3,"mass endpoint")
end
local heavy=assert(damp.new(copied(adaptive,{heavy_gain_s=0})))
assert(run_adaptive(heavy,900,5,.5)==0 and heavy.adapt_state==4,"scheduled zero")
zero_state(heavy)

-- Identical excitation at two calibrated weights changes the gain ceiling.
-- Hold a small velocity cap long enough to exercise anti-windup, then simulate
-- a tighter additional limit imposed by the component which owns the offsets.
local limited=assert(damp.new(copied(adaptive,{max_offset_mps=.012})))
local hit_speed_limit=false
local prior_gain=0
for i=1,1800 do
    local kg=(i<800 or i>=1100) and 1 or 5
    local ceiling=kg==1 and .13 or .04
    local t=i*.04*2*math.pi/2.5
    local n,e,_,_,_,trip=limited:update(.04,0,0,.60*math.cos(t),.35*math.sin(t),kg)
    assert(not trip)
    local speed=math.sqrt(n*n+e*e)
    assert(speed < .012001)
    if speed>.01199 then hit_speed_limit=true end
    assert(limited.gain>=0 and limited.gain<=ceiling+1e-6,"mass-dependent gain ceiling")
    assert(limited.gain-prior_gain < .04/2.5*.13+1e-6,"gain increase faster than one range per period")
    if i==790 or i==1000 or i==1700 then
        assert(close(limited.gain,ceiling,1e-6),"failed to track qualified weight")
    end
    prior_gain=limited.gain
    if i>500 then limited.limited_n,limited.limited_e=n*.75,e*.75 end
    assert(math.abs(limited.north.integral)<1 and math.abs(limited.east.integral)<1,
           "windup in a persistently constrained axis")
end
assert(hit_speed_limit,"stress did not reach saturation")
assert(run_adaptive(limited,1200,1,0)>=0 and limited.adapt_state==2)
assert(limited.north.integral==0 and limited.east.integral==0,"stored integral after quiet")

-- Drive a circular residual of steadily growing amplitude. No individual
-- input approaches the separate hard 2 m/s² observation trip limit.
local probe_cfg=copied(adaptive,{noise_mps2=.002})
local supervised=assert(damp.new(probe_cfg))
local elapsed, first_backoff, last_amplitude=0,nil,0
local function supervise(amplitude)
    elapsed=elapsed+.04
    local phase=2*math.pi*elapsed/2.5
    return supervised:update(.04,0,0,amplitude*math.sin(phase),amplitude*math.cos(phase),2)
end
for i=1,1050 do
    last_amplitude=.009*1.45^(elapsed/2.5)
    assert(last_amplitude<1.8, "test fixture exceeded the high-amplitude protection")
    local n,e,_,_,_,fault,reason=supervise(last_amplitude)
    assert(not fault,"first action should reduce the gain: "..tostring(reason))
    if supervised.backoff==.5 then first_backoff=i; break end
end
assert(first_backoff,"two consecutive increasing cycles did not cause backoff")
for i=1,625 do
    local n,e,_,_,_,fault=supervise(last_amplitude)
    assert(not fault and supervised.backoff==.5,"persistent low gain during steady swing")
end
local tripped=false
for i=1,625 do
    local amplitude=last_amplitude*1.45^(.04*i/2.5)
    assert(amplitude<1.8,"fixture exceeded the high-amplitude protection")
    local n,e,ready,_,_,fault,reason=supervise(amplitude)
    if fault then
        assert(reason=="growth" and n==0 and e==0 and not ready,"wrong second-stage response")
        zero_state(supervised)
        tripped=true
        break
    end
end
assert(tripped,"persistent renewed growth did not trip after backoff")

-- Optional minimum decay supervision: a stationary, clearly measured band
-- amplitude fails a 10%-per-cycle requirement. Test the decay reason
-- independently of the >25%-growth branch by keeping amplitude constant.
local function constant_decay_test(min_decay)
    local controller=assert(damp.new(copied(adaptive,{min_decay_frac=min_decay})))
    local dt=.04
    local first, second=nil,nil
    for i=1,1800 do
        local phase=2*math.pi*i*dt/2.5
        local n,e,ready,_,_,fault,reason=controller:update(dt,0,0,.3*math.sin(phase),.3*math.cos(phase),2)
        if controller.backoff==.5 and not first then first=i end
        if fault then
            assert(reason=="decay" and n==0 and e==0 and not ready)
            second=i
            break
        end
    end
    return first,second
end
local first_miss, second_miss=constant_decay_test(.1)
assert(first_miss and second_miss and second_miss>first_miss+60,
       "minimum-decay backoff must precede the lockout")
first_miss,second_miss=constant_decay_test(0)
assert(not first_miss and not second_miss,"min_decay_frac=0 enabled decay monitoring")
for _,bad in ipairs({-.01,.51}) do
    assert(damp.new(copied(adaptive,{min_decay_frac=bad}))==nil,
           "out-of-range minimum decay accepted")
end
local decaying=assert(damp.new(copied(probe_cfg,{min_decay_frac=.1,noise_mps2=.0002})))
for i=1,1200 do
    local cycles=i*.04/2.5
    local amplitude=.45*.76^cycles
    local phase=2*math.pi*cycles
    local _,_,_,_,_,fault=decaying:update(.04,0,0,amplitude*math.sin(phase),amplitude*math.cos(phase),2)
    assert(not fault and decaying.backoff==1, "adequate decay was classified as failure")
end

-- Constant amplitude, varying phase and command offsets must not trigger the
-- growth latch merely because a sine is temporarily crossing zero.
supervised:reset()
for i=1,2200 do
    local n,e,_,_,_,fault=supervise(.25)
    assert(not fault and supervised.backoff==1,"false growth trigger at steady amplitude")
end

-- An actively driven filter returns to a fresh filter's response after reset.
f:reset()
local fresh=assert(damp.new(adaptive))
for i=1,720 do
    local t=.04*i
    local a,b=.6*math.cos(2.5*t),.3*math.sin(2.5*t)
    local n1,e1=f:update(.04,0,0,a,b,3)
    local n2,e2=fresh:update(.04,0,0,a,b,3)
    assert(close(n1,n2,1e-6) and close(e1,e2,1e-6),"state survived filter reset")
end

local function pump(filter, i)
    local t=.04*i
    local cn,ce=.17*math.sin(.83*t),.15*math.cos(.32*t)
    return filter:update(.04,cn,ce,.53*math.sin(2.4*t)+.85*cn,-.32*math.cos(2.4*t)+.85*ce)
end

local function run_switch_test()
    assert(loadfile(SRC.."/simulation/lib/mocks.lua"))()
    local config={
        RPM_REF=1500,EMPTY=.4,LOADED=.6,CAL_KG=5,LENGTH=2,PERIOD=2.5,
        GAIN=.13,MODEL_K=.85,TAU=.20,DELAY=.08,VMAX=.16,
        LEAD_N=37,LEAD_E=72,PROBE=0,ADAPT=1,GREF_KG=1,GHEAVY=.04,NOISE=.03,
    }
    for name,value in pairs(config) do s.params["HSL_"..name]=value end
    local hsla_count=0
    local log_write=logger.write
    logger.write=function(self,name,labels,fmt,...)
        if name=="HSLA" then hsla_count=hsla_count+1 end
        return log_write(self,name,labels,fmt,...)
    end
    local next_tick=assert(loadfile(os.getenv("HSL_TEST_APPLET") or SRC.."/heli_sling.lua"))()
    local function ticks(count)
        for i=1,count do
            s.t=s.t+40
            local phase=2*math.pi*s.t/2500
            s.an,s.ae=.55*math.sin(phase),.32*math.cos(phase)
            next_tick=next_tick()
            require_ok(next_tick,"adaptive mode failed")
        end
    end
    s.sw=2; ticks(200)
    assert(#s.writes==0,"adaptive mode started on armed high")
    s.sw=0; ticks(2)
    s.sw=2; ticks(600)
    assert(s.writes[#s.writes].t==s.t)
    local excited=false
    for _,w in ipairs(s.writes) do
        excited=excited or w.n*w.n+w.e*w.e>.001^2
        assert(w.n*w.n+w.e*w.e < .16001^2)
    end
    assert(excited and hsla_count>0, "calibrated adaptive loop produced no feedback or PID telemetry")
    s.sw=0; ticks(1)
    local w=s.writes[#s.writes]
    assert(w.t==s.t and w.n==0 and w.e==0 and w.pn==0 and w.pe==0,"RC off did not clear")
    local stopped=#s.writes
    ticks(75)
    assert(#s.writes==stopped)
    s.sw=2; ticks(15)
    assert(#s.writes==stopped,"RC on reused prior warmup state")
    ticks(600)
    assert(s.writes[#s.writes].t==s.t)
    s.head=nil; ticks(1)
    w=s.writes[#s.writes]
    assert(w.t==s.t and w.n==0 and w.e==0 and w.pn==0 and w.pe==0)
    stopped=#s.writes
    s.head=1500; ticks(250)
    assert(#s.writes==stopped,"adaptive loop auto-recovered with switch held high")
    -- Exercise the growth-trip path through the actual flight adapter, not just
    -- the pure filter. A second sequence of growing cycles clears its last
    -- command and keeps the high switch locked until the pilot toggles it.
    s.sw=0; ticks(1); s.sw=2
    local tripped=false
    for i=1,1400 do
        s.t=s.t+40
        local phase=2*math.pi*s.t/2500
        local amplitude=.03*1.42^(.04*i/2.5)
        assert(amplitude<1.8,"growth fixture hit the hard-residual limit")
        s.an,s.ae=amplitude*math.cos(phase),amplitude*math.sin(phase)
        next_tick=next_tick()
        require_ok(next_tick,"growth callback failed")
        if s.msgs[#s.msgs]:find("swing band growing",1,true) then tripped=true; break end
    end
    require_ok(tripped,"flight adapter did not report a growth trip")
    w=s.writes[#s.writes]
    assert(w.t==s.t and w.n==0 and w.e==0 and w.pn==0 and w.pe==0)
    stopped=#s.writes; ticks(250)
    assert(#s.writes==stopped,"growth trip auto-recovered while switch held high")

    s.armed=false; ticks(1)
    s.params.HSL_DEC_MIN=.10
    s.sw=0; s.armed=true; ticks(10); s.sw=2
    local decay_trip=false
    for i=1,1500 do
        ticks(1)
        if s.msgs[#s.msgs]:find("PID decay too slow",1,true) then decay_trip=true; break end
    end
    require_ok(decay_trip,"flight adapter failed to report slow decay on steady oscillations")
    w=s.writes[#s.writes]
    assert(w.t==s.t and w.n==0 and w.e==0 and w.pn==0 and w.pe==0)
    stopped=#s.writes; ticks(250)
    assert(#s.writes==stopped,"decay trip auto-recovered while switch held high")
    s.sw=0; ticks(1); s.sw=2; ticks(100)
    assert(#s.writes==stopped,"pilot reactivation reused filter state after decay trip")
    ticks(100)
    assert(#s.writes>stopped,"new RC edge did not rearm after decay trip")
end
run_switch_test()

-- Reference outputs captured from the pre-adaptive, already-tested controller
-- with N/E phase correction and a nonzero model delay.
local baseline={
    [110]={0,0,false}, [151]={.0156546937,.0209200525,true},
    [270]={.0669499418,.0232023849,true}, [530]={.0662395896,.0173166139,true},
    [720]={.0467007618,-.0071974098,true},
}
local filter=assert(damp.new(fixed))
for i=1,720 do
    local n,e,ready,_,_,fault=pump(filter,i)
    assert(not fault)
    local ref=baseline[i]
    if ref then
        assert(close(n,ref[1],1e-5) and close(e,ref[2],1e-5) and ready==ref[3],
               "legacy output changed at sample "..i)
    end
end
