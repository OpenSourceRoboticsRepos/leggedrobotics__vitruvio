% Minimal Octave port of robotics.RigidBody. Inertia = [Ixx Iyy Izz Iyz Ixz Ixy]
% about the body frame origin (MATLAB convention); CenterOfMass in body frame.
classdef RigidBody < handle
  properties
    Name = '';
    Mass = 1;
    CenterOfMass = [0 0 0];
    Inertia = [1 1 1 0 0 0];
    Joint = [];
    ParentName = '';
  end
  methods
    function obj = RigidBody(name)
      obj.Name = name;
      obj.Joint = robotics.Joint([name '_jnt'], 'fixed');
    end
  end
end
