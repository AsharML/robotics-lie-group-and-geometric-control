function AdT = Adj(Tab)
%ADJ Compute the 6x6 Adjoint matrix Ad_T for homogeneous pose Tab in SE(3).
Rab = Tab(1:3, 1:3);
rab = Tab(1:3, 4);
AdT = [Rab, zeros(3); skew(rab) * Rab, Rab];
end
