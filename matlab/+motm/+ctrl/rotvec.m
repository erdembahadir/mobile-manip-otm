function w = rotvec(R)
%ROTVEC  rotation vector of R (same formula as the Python controller: acos of the trace, axis from the skew part).
    c = (trace(R) - 1) / 2;
    ang = acos(max(-1, min(1, c)));
    if ang < 1e-9, w = zeros(3, 1); return, end
    ax = [R(3,2) - R(2,3); R(1,3) - R(3,1); R(2,1) - R(1,2)] / (2 * sin(ang));
    w = ax * ang;
end
