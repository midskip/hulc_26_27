function C = quatToDcm(q)
arguments (Input)
    q (4,1) double
end

arguments (Output)
    C (3,3) double
end

q = q / norm(q);
w = q(1);
x = q(2);
y = q(3);
z = q(4);

C = [1 - 2 * (y^2 + z^2), 2 * (x * y - z * w), 2 * (x * z + y * w); ...
     2 * (x * y + z * w), 1 - 2 * (x^2 + z^2), 2 * (y * z - x * w); ...
     2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x^2 + y^2)];
end
