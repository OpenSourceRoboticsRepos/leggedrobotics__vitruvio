% Minimal Octave port of robotics.Joint (MATLAB Robotics System Toolbox).
% Supports 'revolute' (axis = local z, as in MATLAB's default) and 'fixed'.
classdef Joint < handle
  properties
    Name = '';
    Type = 'fixed';
    JointAxis = [0 0 1];
    JointToParentTransform = eye(4);
    ChildToJointTransform = eye(4);
  end
  methods
    function obj = Joint(name, type)
      if nargin > 0, obj.Name = name; end
      if nargin > 1, obj.Type = type; end
    end
    function setFixedTransform(obj, T)
      obj.JointToParentTransform = T;
    end
  end
end
