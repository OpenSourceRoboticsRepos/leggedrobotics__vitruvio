function R = quat2rotm(q)
% Octave replacement for Robotics System Toolbox quat2rotm; q = [w x y z] (Nx4).
  q = q ./ sqrt(sum(q.^2, 2));
  N = size(q,1); R = zeros(3,3,N);
  for i = 1:N
    w = q(i,1); x = q(i,2); y = q(i,3); z = q(i,4);
    R(:,:,i) = [1-2*(y^2+z^2), 2*(x*y-w*z), 2*(x*z+w*y);
                2*(x*y+w*z), 1-2*(x^2+z^2), 2*(y*z-w*x);
                2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x^2+y^2)];
  end
end
