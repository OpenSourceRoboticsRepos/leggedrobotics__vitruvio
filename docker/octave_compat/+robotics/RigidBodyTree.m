% Minimal Octave port of robotics.RigidBodyTree ('DataFormat','row').
% Implements addBody and inverseDynamics (recursive Newton-Euler, fixed base,
% gravity), which is all Vitruvio needs. show() draws a stick figure.
classdef RigidBodyTree < handle
  properties
    Bodies = {};
    BodyNames = {};
    Gravity = [0 0 0];
    DataFormat = 'struct';
    BaseName = 'base';
  end
  methods
    function obj = RigidBodyTree(varargin)
      for k = 1:2:numel(varargin)
        if strcmpi(varargin{k}, 'DataFormat'), obj.DataFormat = varargin{k+1}; end
      end
    end
    function addBody(obj, body, parentName)
      % copy (MATLAB addBody stores a copy)
      b = robotics.RigidBody(body.Name);
      b.Mass = body.Mass; b.CenterOfMass = body.CenterOfMass(:)';
      b.Inertia = body.Inertia;
      j = robotics.Joint(body.Joint.Name, body.Joint.Type);
      j.JointAxis = body.Joint.JointAxis;
      j.JointToParentTransform = body.Joint.JointToParentTransform;
      j.ChildToJointTransform = body.Joint.ChildToJointTransform;
      b.Joint = j; b.ParentName = parentName;
      obj.Bodies{end+1} = b; obj.BodyNames{end+1} = body.Name;
    end
    function n = numJoints(obj)
      n = 0;
      for i = 1:numel(obj.Bodies)
        if ~strcmp(obj.Bodies{i}.Joint.Type, 'fixed'), n = n + 1; end
      end
    end
    function [T, R, p, z, qd_, qdd_, parent] = kinematics_(obj, q, qd, qdd)
      nb = numel(obj.Bodies); T = cell(1,nb); R = cell(1,nb); p = cell(1,nb);
      z = cell(1,nb); qd_ = zeros(1,nb); qdd_ = zeros(1,nb); parent = zeros(1,nb);
      k = 0;
      for i = 1:nb
        b = obj.Bodies{i}; j = b.Joint;
        idx = find(strcmp(obj.BodyNames, b.ParentName), 1);
        if isempty(idx), parent(i) = 0; else parent(i) = idx; end
        ax = j.JointAxis(:)/norm(j.JointAxis);
        if strcmp(j.Type, 'fixed')
          Tj = eye(4); z{i} = [0;0;0];
        else
          k = k + 1;
          Tj = eye(4); Tj(1:3,1:3) = robotics.RigidBodyTree.axang_(ax, q(k)); z{i} = ax;
          qd_(i) = qd(k); qdd_(i) = qdd(k);
        end
        Tl = j.JointToParentTransform * Tj * j.ChildToJointTransform; % body i in parent
        R{i} = Tl(1:3,1:3); p{i} = Tl(1:3,4);
        % joint axis expressed in body frame
        z{i} = j.ChildToJointTransform(1:3,1:3)' * z{i};
        if parent(i) == 0, T{i} = Tl; else T{i} = T{parent(i)} * Tl; end
      end
    end
    function tau = inverseDynamics(obj, q, qd, qdd, fext)
      nq = obj.numJoints();
      if nargin < 3 || isempty(qd), qd = zeros(1,nq); end
      if nargin < 4 || isempty(qdd), qdd = zeros(1,nq); end
      [~, R, p, z, qdv, qddv, parent] = obj.kinematics_(q, qd, qdd);
      nb = numel(obj.Bodies);
      w = cell(1,nb); wd = cell(1,nb); a = cell(1,nb); f = cell(1,nb); n = cell(1,nb);
      w0 = [0;0;0]; wd0 = [0;0;0]; a0 = -obj.Gravity(:);
      for i = 1:nb
        if parent(i) == 0, wp = w0; wdp = wd0; ap = a0;
        else wp = w{parent(i)}; wdp = wd{parent(i)}; ap = a{parent(i)}; end
        Rt = R{i}';
        w{i}  = Rt*wp + z{i}*qdv(i);
        wd{i} = Rt*wdp + cross(Rt*wp, z{i}*qdv(i)) + z{i}*qddv(i);
        a{i}  = Rt*(ap + cross(wdp, p{i}) + cross(wp, cross(wp, p{i})));
        b = obj.Bodies{i}; m = b.Mass; c = b.CenterOfMass(:); Iv = b.Inertia;
        Io = [Iv(1) Iv(6) Iv(5); Iv(6) Iv(2) Iv(4); Iv(5) Iv(4) Iv(3)];
        f{i} = m*(a{i} + cross(wd{i}, c) + cross(w{i}, cross(w{i}, c)));
        n{i} = Io*wd{i} + cross(w{i}, Io*w{i}) + m*cross(c, a{i});
      end
      if nargin >= 5 && ~isempty(fext)
        for i = 1:nb   % fext: 6 x nb, [torque; force] in base frame
          % not used by Vitruvio
        end
      end
      for i = nb:-1:1
        if parent(i) ~= 0
          P = parent(i);
          f{P} = f{P} + R{i}*f{i};
          n{P} = n{P} + R{i}*n{i} + cross(p{i}, R{i}*f{i});
        end
      end
      tau = zeros(1, nq); k = 0;
      for i = 1:nb
        if ~strcmp(obj.Bodies{i}.Joint.Type, 'fixed')
          k = k + 1; tau(k) = z{i}' * n{i};
        end
      end
      if ~strcmp(obj.DataFormat, 'row'), tau = tau(:); end
    end
    function T = getTransform(obj, q, bodyName)
      T0 = obj.kinematics_(q, zeros(size(q)), zeros(size(q)));
      T = T0{find(strcmp(obj.BodyNames, bodyName), 1)};
    end
    function h = show(obj, q, varargin)
      T = obj.kinematics_(q, zeros(size(q)), zeros(size(q)));
      P = zeros(numel(T)+1, 3);
      for i = 1:numel(T), P(i+1,:) = T{i}(1:3,4)'; end
      h = plot3(P(:,1), P(:,2), P(:,3), 'o-'); axis equal;
    end
  end
  methods (Static)
    function Rm = axang_(u, th)
      c = cos(th); s = sin(th); C = 1 - c; x = u(1); y = u(2); zz = u(3);
      Rm = [x*x*C+c, x*y*C-zz*s, x*zz*C+y*s; y*x*C+zz*s, y*y*C+c, y*zz*C-x*s; zz*x*C-y*s, zz*y*C+x*s, zz*zz*C+c];
    end
  end
end
