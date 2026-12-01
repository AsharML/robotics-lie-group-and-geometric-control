function R_ref = Rot_ref(phi, type)
%ROT_REF Elementary rotation matrix about axis 1 (X), 2 (Y), or 3 (Z).
if type == 1
    R_ref = [1, 0, 0; 0, cos(phi), -sin(phi); 0, sin(phi), cos(phi)];
elseif type == 2
    R_ref = [cos(phi), 0, sin(phi); 0, 1, 0; -sin(phi), 0, cos(phi)];
else
    R_ref = [cos(phi), -sin(phi), 0; sin(phi), cos(phi), 0; 0, 0, 1];
end
end
