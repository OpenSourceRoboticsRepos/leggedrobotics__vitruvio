% Checks the Octave port of robotics.RigidBodyTree/inverseDynamics against the
% closed-form dynamics of a planar 2-link arm (gravity along -y, joints about z),
% including a point mass on a fixed joint, as Vitruvio uses for actuators/feet.
function ok = test_rnea()
  m1 = 1.3; m2 = 0.7; m3 = 0.4; l1 = 0.25; l2 = 0.33; c1 = 0.12; c2 = 0.16; I1 = 0.01; I2 = 0.02;
  r = robotics.RigidBodyTree('DataFormat', 'row');
  b1 = robotics.RigidBody('b1'); j1 = robotics.Joint('j1', 'revolute'); b1.Joint = j1;
  b1.Mass = m1; b1.CenterOfMass = [c1 0 0]; b1.Inertia = [0 I1+m1*c1^2 I1+m1*c1^2 0 0 0];
  b2 = robotics.RigidBody('b2'); j2 = robotics.Joint('j2', 'revolute');
  T = eye(4); T(1,4) = l1; setFixedTransform(j2, T); b2.Joint = j2;
  b2.Mass = m2; b2.CenterOfMass = [c2 0 0]; b2.Inertia = [0 I2+m2*c2^2 I2+m2*c2^2 0 0 0];
  b3 = robotics.RigidBody('b3'); j3 = robotics.Joint('j3', 'fixed');
  T = eye(4); T(1,4) = l2; setFixedTransform(j3, T); b3.Joint = j3; b3.Mass = m3; b3.Inertia = zeros(1,6);
  addBody(r, b1, 'base'); addBody(r, b2, 'b1'); addBody(r, b3, 'b2'); r.Gravity = [0 -9.81 0];
  g = 9.81; err = 0;
  for k = 1:20
    q = randn(1,2); qd = randn(1,2); qdd = randn(1,2);
    tau = inverseDynamics(r, q, qd, qdd);
    % closed form: link2 has mass m2 (com c2, inertia I2) + point mass m3 at l2
    M2 = m2 + m3; C2 = (m2*c2 + m3*l2)/M2; J2 = I2 + m2*c2^2 + m3*l2^2;   % about joint 2
    J1 = I1 + m1*c1^2;
    cs = cos(q(2)); sn = sin(q(2));
    M11 = J1 + J2 + M2*l1^2 + 2*M2*l1*C2*cs; M12 = J2 + M2*l1*C2*cs; M22 = J2;
    h = M2*l1*C2*sn;
    G1 = (m1*c1 + M2*l1)*g*cos(q(1)) + M2*C2*g*cos(q(1)+q(2)); G2 = M2*C2*g*cos(q(1)+q(2));
    tref = [M11*qdd(1) + M12*qdd(2) - h*(2*qd(1)*qd(2) + qd(2)^2) + G1, ...
            M12*qdd(1) + M22*qdd(2) + h*qd(1)^2 + G2];
    err = max(err, max(abs(tau - tref)));
  end
  ok = err < 1e-9;
  fprintf('[test] RNEA port vs closed-form 2-link dynamics: max |error| = %.2e Nm -> %s\n', err, ifelse_(ok, 'OK', 'MISMATCH'));
end
