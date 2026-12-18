% FakeRobot - stand-in for the Robot class so the Phase 2 scripts can be
% tested without hardware (cfg.dryRun = true). Same methods and units as Robot:
% degrees, deg/s, mA. Each joint follows the commanded velocity with a
% first-order lag, velocity commands are quantized like the real servo
% (0.229 rev/min per tick), and positions are quantized to 4096 ticks/rev.
classdef FakeRobot < handle
    properties
        q    = [4 -6 5 3];   % deg, start slightly away from home
        qd   = zeros(1,4);   % deg/s
        cmd  = zeros(1,4);   % deg/s
        mode = 'p';
        tau  = 0.03;         % s, velocity response time constant
        clk
        lastT = 0;
        port_num = -1;
    end
    methods
        function self = FakeRobot()
            self.clk = tic;
        end
        function writeMode(self, m)
            self.advance(); self.mode = m; self.cmd = zeros(1,4); self.qd = zeros(1,4);
        end
        function writeTime(~, varargin)
        end
        function writeMotorState(~, ~)
        end
        function writeJoints(self, goals)
            self.advance(); self.q = goals(:)'; self.qd = zeros(1,4);
        end
        function writeVelocities(self, v)
            self.advance();
            tick = 0.229 * 6;                       % deg/s per velocity tick
            self.cmd = round(v(:)' / tick) * tick;
        end
        function r = getJointsReadings(self)
            self.advance();
            res = 360 / 4096;
            r = [round(self.q / res) * res; self.qd; zeros(1,4)];
        end
        function advance(self)
            t = toc(self.clk); h = t - self.lastT; self.lastT = t;
            if ~any(strcmp(self.mode, {'v', 'velocity'})), return; end
            a = 1 - exp(-h / self.tau);
            qdNew = self.qd + a * (self.cmd - self.qd);
            self.q = self.q + h * 0.5 * (self.qd + qdNew);
            self.qd = qdNew;
        end
    end
end
