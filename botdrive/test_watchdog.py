"""Run with a fake CAN transport only, no actual drive or network."""
import sys,types,struct,time,threading,unittest,os
from unittest.mock import Mock,patch
sys.modules['can']=types.SimpleNamespace(CanError=OSError)
import botdrive as d
class Done(BaseException):pass
class Fake:
    def __init__(self):
        self.bus=Mock()
        self.enabled=False
        self.done=False
        self.outputs=[]
        self.speed=0
        self.fail=None
    def set_rpm(self,a,b):
        self.outputs.append((time.monotonic(),a,b))
    def disable(self):
        self.set_rpm(0,0)
        self.enabled=False
    def enable(self): self.enabled=True
    def write(self,*args):self.enabled=False
    def status(self):
        if self.done: raise Done()
        if self.fail:
            fn,self.fail=self.fail,None
            fn()
        return (0x27,0x27) if self.enabled else (0x1421,0x1421)
    def read(self,i,j):
        return struct.pack('<i',self.speed if i==0x606c else (2680 if i==0x2035 else 0))
class Test(unittest.TestCase):
    def setUp(self):
        self.f=Fake()
        self.c=c=d.Controller()
        self.mock=patch.object(d,'Zlac',return_value=self.f)
        self.mock.start()
        def loop():
            try:c.run()
            except Done:pass
        self.t=threading.Thread(target=loop,daemon=True)
        self.t.start()
        assert c.stopped.wait(1)
    def tearDown(self):
        self.f.done=True
        self.t.join(2)
        self.mock.stop()
        assert not self.t.is_alive()
    def move(self,scan=True):
        c=self.c
        assert c.arm(scan=scan) is not False
        assert c.command("web:dummy",0,-.5)
        time.sleep(.13)
        assert self.f.outputs[-1][1]!=0
    def test_stop(self):
        self.move()
        self.f.speed=1
        self.c.stop()
        assert not self.c.stopped.wait(.25)
        assert self.c.arm() is False
        self.f.speed=0
        assert self.c.stopped.wait(.22)
        assert not self.f.enabled
    def test_timeout(self):
        self.move()
        assert self.c.stopped.wait(.65)
        assert not self.f.enabled
    def test_slow(self):
        self.move(False)
        self.f.fail=lambda:time.sleep(.53)
        time.sleep(1.1)
        assert self.c.stopped.is_set()
        assert not any(a for t,a,b in self.f.outputs if t-self.c.cmd_t>=.5)
    def test_ioerror(self):
        self.move(False)
        def fail(): raise TimeoutError()
        self.f.fail=fail
        assert self.c.stopped.wait(.8)
        assert not self.f.enabled and self.f.outputs[-1][1:]==(0,0)
    def test_scan_deadline(self):
        with patch.object(d,'SCAN_LIMIT',.3):
            self.move()
            assert self.c.arm(scan=True) is False
            for _ in range(7):
                self.c.command("web:dummy",0,-.5)
                time.sleep(.05)
            assert self.c.stopped.wait(.2)
            assert not self.f.enabled
    def test_delayed_stop(self):
        self.move(False)
        frozen=threading.Event()
        resume=threading.Event()
        def freeze():
            frozen.set()
            resume.wait(2)
        self.f.fail=freeze
        assert frozen.wait(1)
        self.c.stop()
        assert not self.c.stopped.wait(.24)
        resume.set()
        assert self.c.stopped.wait(.35)
if __name__=='__main__':
    if 'freeze' in sys.argv:
        f=Fake()
        d.Zlac=lambda *args:f
        d.CTRL.start()
        assert d.CTRL.stopped.wait(1)
        time.sleep(1.2)
        f.fail=lambda:time.sleep(8)
        time.sleep(10)
    else: unittest.main()
