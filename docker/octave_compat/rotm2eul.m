function eul = rotm2eul(R, seq)
% Octave replacement for Robotics System Toolbox rotm2eul (only 'ZYX').
  if nargin > 1 && ~strcmpi(seq, 'ZYX'), error('rotm2eul: only ZYX supported'); end
  N = size(R,3); eul = zeros(N,3);
  for i = 1:N
    r = R(:,:,i);
    sy = -r(3,1); sy = max(min(sy,1),-1);
    eul(i,:) = [atan2(r(2,1), r(1,1)), asin(sy), atan2(r(3,2), r(3,3))];
  end
end
