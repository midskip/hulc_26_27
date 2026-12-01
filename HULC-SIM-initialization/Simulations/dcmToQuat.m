function q = dcmToQuat(C)
arguments (Input)
    C (3,3) double
end

arguments (Output)
    q (4,1) double
end

tr = trace(C);

if tr > 0
    s = sqrt(tr + 1) * 2;
    q = [s / 4; (C(3,2) - C(2,3)) / s; (C(1,3) - C(3,1)) / s; (C(2,1) - C(1,2)) / s];
elseif C(1,1) > C(2,2) && C(1,1) > C(3,3)
    s = sqrt(1 + C(1,1) - C(2,2) - C(3,3)) * 2;
    q = [(C(3,2) - C(2,3)) / s; s / 4; (C(1,2) + C(2,1)) / s; (C(1,3) + C(3,1)) / s];
elseif C(2,2) > C(3,3)
    s = sqrt(1 + C(2,2) - C(1,1) - C(3,3)) * 2;
    q = [(C(1,3) - C(3,1)) / s; (C(1,2) + C(2,1)) / s; s / 4; (C(2,3) + C(3,2)) / s];
else
    s = sqrt(1 + C(3,3) - C(1,1) - C(2,2)) * 2;
    q = [(C(2,1) - C(1,2)) / s; (C(1,3) + C(3,1)) / s; (C(2,3) + C(3,2)) / s; s / 4];
end

q = q / norm(q);
if q(1) < 0
    q = -q;
end
end
