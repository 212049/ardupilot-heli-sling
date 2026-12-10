s={t=0,mode=5,mi=17,armed=true,airborne=true,av=true,ekf=true,interlocked=true,
   rc_ok=true,sw=0, head=1500,esc=9000,col=.5,pilot=0,an=0,ae=0,cn=0,ce=0,
   vn=0,ve=0,vd=0,roll=0,pitch=0,yaw=0,tele={},msgs={},writes={},params={FRAME_CLASS=6}}
local function methods(data, extras)
    local t = extras or {}
    for _, key in ipairs({'x','y','z'}) do
        t[key] = function(self,v)
            if v==nil then return data[key] end
            data[key]=v
        end
    end
    return t
end
local function vec(x,y,z) return methods({x=x or 0,y=y or 0,z=z or 0}) end
Vector3f=vec
function Parameter(key)
    return {name=key,init=function(self,n) self.name=n return s.params[n]~=nil end,
            get=function(self) return s.params[self.name] end}
end
param={
    add_table=function(self,id,prefix,count) self.prefix=prefix;return true end,
    add_param=function(self,id,index,name,default)
        s.params[self.prefix..name]=s.params[self.prefix..name] or default; return true end,
    get=function(self,name) return s.params[name] end }
local wc={}
wc.__index=wc
local function time(n) return setmetatable({n=n},wc) end
local function val(v) if type(v)=='number' then return v end; return v.n end
wc.tofloat=val
wc.toint=val
wc.__sub=function(a,b) return time((val(a)-val(b))%2^32) end
wc.__add=function(a,b) return time((val(a)+val(b))%2^32) end
wc.__lt=function(a,b) return val(a)<val(b) end
wc.__le=function(a,b) return val(a)<=val(b) end
millis=function() return time(s.t) end
micros=function() return time(s.t*1000) end
arming={is_armed=function()return s.armed end}
motors={get_throttle=function()return s.col end,get_interlock=function()return s.interlocked end}
RPM={get_rpm=function()return s.head end}
esc_telem={get_rpm=function() return s.esc end}
local ch={get_aux_switch_pos=function()return s.sw end,
          norm_input=function()return s.pilot end,norm_input_dz=function()return s.pilot end}
rc={has_valid_input=function()return s.rc_ok end, find_channel_for_option=function()return ch end,
    get_aux_cached=function()return s.sw end, get_channel=function()return ch end,
    get_pwm=function()return 1500+s.pilot*400 end}
mission={get_current_nav_id=function()return s.mi end}
vehicle={get_mode=function()return s.mode end,get_likely_flying=function()return s.airborne end,
         has_ekf_failsafed=function() return not s.ekf end,
         is_taking_off=function() return false end,is_landing=function()return false end}
ahrs={healthy=function()return s.ekf end,get_roll=function()return s.roll end,
    get_pitch=function()return s.pitch end,get_yaw=function()return s.yaw end,
    get_gyro=function()return vec() end,get_velocity_NED=function()return vec(s.vn,s.ve,s.vd) end,
    get_accel=function()return vec(s.an,s.ae,-9.81) end,
    body_to_earth=function(self,v)return v end}
gcs={send_named_float=function(self,k,v)s.tele[k]=v end,
    send_text=function(self,l,msg)table.insert(s.msgs,msg)end}
logger={write=function(self,name,labels,fmt,...)
    local _, commas=labels:gsub(",","")
    assert(#name<=4 and #labels<58 and #fmt<15 and #fmt==commas+1 and #fmt==select("#",...),"AP logger field mismatch")
    s.lastlog={name,labels,fmt,...}
end}
poscontrol={get_accel_target=function()if s.av then return vec(s.cn,s.ce,0) end end,
    get_posvelaccel_offset=function()return vec(),vec(),vec() end,
    set_posvelaccel_offset=function(self,p,v,a)
        table.insert(s.writes,{t=s.t,n=v:x(),e=v:y(),d=v:z(),pn=p:x(),pe=p:y(),pd=p:z(),a=a});return true end}
function require_ok(ok,msg)
    assert(ok, (msg or 'expectation')..' : '..table.concat(s.msgs,', '))
end
