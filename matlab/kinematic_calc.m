function R = kinematic_calc(stlFile, saveFigs)
% CR_V20_segment10_evidence  Measure segment 10 of CR_3D_V20.STL and the joint
% between segments 9 and 10, straight from the mesh, and show the evidence.
%
%   R = CR_V20_segment10_evidence                       % uses 'CR_3D_V20.STL'
%   R = CR_V20_segment10_evidence('CR_3D_V20.STL', true) % also saves PNG figures
%
% What it does (each step prints numbers and draws a figure):
%   1. Reads the binary STL (own reader, no toolboxes).
%   2. Finds the arm axis from the neck tubes and locates the three necks
%      around segment 10 (z ~ 137.7, 167.8, 194.5 mm).
%   3. Slices the arm with the vertical plane through tendon 1 (32 deg) to get a
%      2-D side profile (r = distance from the axis, z = height).
%   4. Fits straight lines to the two faces of the V-gap at each joint and
%      reports the wedge (compression) angle.
%   5. Finds the tendon holes in the guide blocks of segments 9, 10 and 11.
%   6. Rotates the upper segment onto the lower one until they touch
%      (hinge model and constant-curvature neck model): closure angle.
%   7. Computes tendon length vs bend angle for all 3 tendons, moment arm,
%      total compression at closure, and a rough tension estimate.
%
% Numbering: segment 1 = tip piece, counted downward; base block not counted.
% Segment 10 = body between the necks at z ~ 137.7 and 167.8 mm.
% Units: mm, degrees (radians inside the maths), N.
% Tested in GNU Octave 8; uses only base MATLAB functions.

if nargin < 1 || isempty(stlFile), stlFile = 'CR_3D_V20.STL'; end
if nargin < 2, saveFigs = false; end

% ---------------- settings ----------------
tendonAz  = [32 152 272];   % tendon / fin directions (deg), measured earlier
planeAz   = 32;             % slice plane through tendon 1
rCut      = 2.6;            % ignore material closer than this to the axis (neck tube) in contact checks
E_MPa     = 26;             % TPU 95A datasheet value (ASSUMED, not calibrated)
rho       = 1.2e-3;         % g/mm^3 (1.2 g/cm^3)

% ---------------- 1. read STL ----------------
[V1,V2,V3] = readBinarySTL(stlFile);
allV = [V1;V2;V3];
fprintf('\n=== 1. STL ===\n%d triangles, size %.1f x %.1f x %.1f mm\n', size(V1,1), max(allV)-min(allV));

% ---------------- 2. axis and necks ----------------
% Axis = centre of the neck ring (bore) at a neck. A first guess from the bounding
% box is refined with the ring centroid at z = 168.
c0 = [35.3 38.5];
ax = c0;
for it = 1:2
    P = horizSlicePts(V1,V2,V3,168.0);
    ax = mean(P(:,1:2),1);
end
fprintf('\n=== 2. Axis and necks ===\nAxis (x,y) = (%.3f, %.3f) mm\n', ax);

zs = 125:0.05:200;
rmax = zeros(size(zs));
for k = 1:numel(zs)
    P = horizSlicePts(V1,V2,V3,zs(k));
    rmax(k) = max(hypot(P(:,1)-ax(1), P(:,2)-ax(2)));
end
% necks = runs where the section is only the thin tube (rmax < 3 mm)
isNeck = rmax < 3;
d = diff([0 isNeck 0]); s = find(d==1); e = find(d==-1)-1;
neck = struct('zc',{},'z0',{},'z1',{},'ro',{},'L',{});
for k = 1:numel(s)
    idx = s(k):e(k);
    rmin = min(rmax(idx));
    tube = idx(rmax(idx) < rmin + 0.03);
    neck(end+1) = struct('zc',(zs(tube(1))+zs(tube(end)))/2, 'z0',zs(tube(1)), ...
        'z1',zs(tube(end)), 'ro',rmin, 'L',zs(tube(end))-zs(tube(1))+0.05); %#ok<AGROW>
end
% bore radius from the neck ring
P = horizSlicePts(V1,V2,V3,neck(2).zc);
ri = min(hypot(P(:,1)-ax(1), P(:,2)-ax(2)));
fprintf('Necks found between z=125 and 200 (outer radius, tube length):\n');
for k = 1:numel(neck)
    fprintf('  neck at z = %6.2f  (tube %6.2f..%6.2f, L = %.2f mm), outer r = %.3f mm\n', ...
        neck(k).zc, neck(k).z0, neck(k).z1, neck(k).L, neck(k).ro);
end
fprintf('  bore radius = %.3f mm\n', ri);
zLow = neck(1).zc; zJ = neck(2).zc; zHigh = neck(3).zc;   % 10|11, 9|10, 8|9
fprintf('Segment 10: z %.2f -> %.2f (height %.2f mm)\nSegment 9 : z %.2f -> %.2f (height %.2f mm)\n', ...
    zLow, zJ, zJ-zLow, zJ, zHigh, zHigh-zJ);

% volumes (area of each horizontal section, integrated in z)
vol10 = segVolume(V1,V2,V3,zLow,zJ,ax);
vol9  = segVolume(V1,V2,V3,zJ,zHigh,ax);
fprintf('Volume seg 10 = %.0f mm^3 (%.2f g), seg 9 = %.0f mm^3 (%.2f g) at 1.2 g/cm^3\n', ...
    vol10, vol10*rho, vol9, vol9*rho);

figure('Name','Neck profile'); plot(zs, rmax, 'k-'); hold on; grid on;
for k = 1:numel(neck), xline_(neck(k).zc); end
xlabel('z (mm)'); ylabel('largest radius in section (mm)');
title('Necks = flat minima of the section radius');
saveIf(saveFigs,'fig1_neck_profile.png');

% ---------------- 3. side profile in the tendon-1 plane ----------------
[Rs,Zs] = planeSlice(V1,V2,V3,ax,planeAz);   % each row = one boundary segment [r0 r1], [z0 z1]
figure('Name','Side profile'); hold on; axis equal; grid on;
plot(Rs', Zs', 'k-');
inSeg10 = all(Zs > zLow & Zs < zJ, 2); inSeg9 = all(Zs > zJ & Zs < zHigh, 2);
plot(Rs(inSeg10,:)', Zs(inSeg10,:)', 'b-', 'LineWidth', 1.5);
plot(Rs(inSeg9,:)',  Zs(inSeg9,:)',  'r-', 'LineWidth', 1.5);
xlim([-10 45]); xlabel('r toward tendon 1 (mm)'); ylabel('z (mm)');
title('Slice through tendon 1: segment 10 (blue), segment 9 (red)');
saveIf(saveFigs,'fig2_side_profile.png');

% ---------------- 4. V-gap (compression angle) ----------------
fprintf('\n=== 4. V-gap faces (compression angle) ===\n');
rr = linspace(3.5, 15, 40);
J(1) = fitWedge(Rs,Zs,zJ,rr);   J(1).name = '9|10';
J(2) = fitWedge(Rs,Zs,zLow,rr); J(2).name = '10|11';
for k = 1:2
    fprintf(['joint %-5s: lower face %.2f deg below horizontal, upper face %.2f deg above,\n' ...
             '             V angle = %.2f deg, V apex at r = %.2f, z = %.2f (max fit error %.3f mm)\n' ...
             '             gap height at r = 5/10/15 mm: %.2f / %.2f / %.2f mm\n'], ...
        J(k).name, J(k).aLow, J(k).aUp, J(k).V, J(k).rApex, J(k).zApex, J(k).err, ...
        polyval(J(k).pUp,5)-polyval(J(k).pLow,5), polyval(J(k).pUp,10)-polyval(J(k).pLow,10), ...
        polyval(J(k).pUp,15)-polyval(J(k).pLow,15));
end

% ---------------- 5. tendon holes ----------------
fprintf('\n=== 5. Tendon holes (in the tendon-1 plane) ===\n');
H10 = findHole(Rs,Zs,zLow,zJ);   H9 = findHole(Rs,Zs,zJ,zHigh);
H11 = findHole(Rs,Zs,zLow-35,zLow);
prt = @(n,H) fprintf('seg %-2s hole: z %.2f..%.2f, centre r %.2f -> %.2f, dia %.2f mm, tilt %.2f deg inward\n', ...
    n, H.z(1), H.z(end), H.r(1), H.r(end), H.dia, H.tilt);
prt('11',H11); prt('10',H10); prt('9',H9);
A  = [H10.r(end) H10.z(end)];   % tendon leaves seg 10 here (top of hole)
B  = [H9.r(1)    H9.z(1)];      % tendon enters seg 9 here (bottom of hole)
A2 = [H11.r(end) H11.z(end)];   % for joint 10|11
B2 = [H10.r(1)   H10.z(1)];

% ---------------- 6. closure by contact ----------------
fprintf('\n=== 6. Closure angle by rigid contact (rotate upper segment onto lower) ===\n');
pts = densify(Rs,Zs,0.1);                      % boundary points every 0.1 mm
up9  = pts(pts(:,1)>rCut & pts(:,2)>zJ   & pts(:,2)<zHigh,:);
lo10 = pts(pts(:,1)>rCut & pts(:,2)>zLow & pts(:,2)<zJ,:);
up10 = lo10;
lo11 = pts(pts(:,1)>rCut & pts(:,2)>zLow-40 & pts(:,2)<zLow,:);
segMask = any(Zs > zLow-45 & Zs < zHigh+5, 2);
Rsub = Rs(segMask,:); Zsub = Zs(segMask,:);
models = {'hinge','cc'};
thClose = zeros(2,2); touch = cell(2,2);
for m = 1:2
    [thClose(1,m), touch{1,m}] = closeAngle(up9, lo10, zJ,  neck(2).L, models{m}, Rsub, Zsub, rCut);
    [thClose(2,m), touch{2,m}] = closeAngle(up10, lo11, zLow, neck(1).L, models{m}, Rsub, Zsub, rCut);
end
for k = 1:2
    fprintf('joint %-5s: hinge model %.2f deg, bending-neck (constant curvature) model %.2f deg; first touch near r=%.1f z=%.1f\n', ...
        J(k).name, thClose(k,1), thClose(k,2), touch{k,1}(1), touch{k,1}(2));
end

% figure: joint 9|10 open and closed
figure('Name','Joint 9|10');
subplot(1,2,1); hold on; axis equal; grid on;
plot(Rs(segMask,:)', Zs(segMask,:)', 'k-');
rl = linspace(J(1).rApex, 20, 2);
plot(rl, polyval(J(1).pLow,rl), 'b--', rl, polyval(J(1).pUp,rl), 'r--', 'LineWidth', 1.2);
plot(0, zJ, 'ko', 'MarkerFaceColor','y');
plot([A(1) B(1)], [A(2) B(2)], 'g-', 'LineWidth', 2); plot(A(1),A(2),'gs',B(1),B(2),'gs');
xlim([-5 30]); ylim([zLow-5 zHigh+5]);
title(sprintf('Open: V %.1f deg, span %.1f mm', J(1).V, norm(B-A)));
xlabel('r (mm)'); ylabel('z (mm)');
subplot(1,2,2); hold on; axis equal; grid on;
th = deg2rad(thClose(1,1));
plot(lo10(:,1), lo10(:,2), 'b.', 'MarkerSize', 3);
q = moveUpper(up9, th, zJ, neck(2).L, 'hinge'); plot(q(:,1), q(:,2), 'r.', 'MarkerSize', 3);
Bc = moveUpper(B, th, zJ, neck(2).L, 'hinge');
plot([A(1) Bc(1)], [A(2) Bc(2)], 'g-', 'LineWidth', 2); plot(0, zJ, 'ko', 'MarkerFaceColor','y');
xlim([-5 30]); ylim([zLow-5 zHigh+5]);
title(sprintf('Closed %.1f deg, span %.1f mm', thClose(1,1), norm(Bc-A)));
xlabel('r (mm)');
saveIf(saveFigs,'fig3_joint_9_10_open_closed.png');

% ---------------- 7. tendon lengths, moment arm, compression, force ----------------
R = struct();
jointsT = {zJ, neck(2).L, A, B, thClose(1,1), '9|10', neck(2).ro; ...
           zLow, neck(1).L, A2, B2, thClose(2,1), '10|11', neck(1).ro};
for k = 1:2
    [zp, L, Aa, Bb, thMax, nm, ro] = jointsT{k,:};
    fprintf('\n=== 7. Tendons across joint %s (bending toward tendon 1, phi = %d deg) ===\n', nm, planeAz);
    L0 = tendonLengths(Aa, Bb, zp, L, 0, planeAz, tendonAz, 'hinge');
    fprintf('Straight span (hole exit -> next hole entry): %.3f mm\n', L0(1));
    thList = [5 10 20 30 40 thMax];
    fprintf('  theta  |  hinge: T1      T2      T3   |  bending neck: T1   T2      T3   (mm, - = shorter)\n');
    for t = thList
        h = tendonLengths(Aa,Bb,zp,L,deg2rad(t),planeAz,tendonAz,'hinge') - L0;
        c = tendonLengths(Aa,Bb,zp,L,deg2rad(t),planeAz,tendonAz,'cc') - L0;
        fprintf('  %6.2f | %7.3f %7.3f %7.3f | %7.3f %7.3f %7.3f\n', t, h, c);
    end
    % moment arm = perpendicular distance from pivot to tendon line (= -dL/dtheta at 0)
    AB = Bb - Aa; AP = [0 zp] - Aa;
    d  = abs(AB(1)*AP(2) - AB(2)*AP(1)) / norm(AB);
    epsT = 1e-6;
    dnum = -(tendonLengths(Aa,Bb,zp,L,epsT,planeAz,tendonAz,'hinge') - L0)/epsT;
    fprintf('Moment arm (geometry) d = %.3f mm; numerical dL/dtheta = [%.3f %.3f %.3f] mm/rad\n', d, -dnum);
    Lc = tendonLengths(Aa,Bb,zp,L,deg2rad(thMax),planeAz,tendonAz,'hinge');
    fprintf('TOTAL COMPRESSION at closure (%.2f deg): span %.2f -> %.2f mm = %.2f mm shorter; T2,T3 +%.2f mm\n', ...
        thMax, L0(1), Lc(1), L0(1)-Lc(1), Lc(2)-L0(2));
    I = pi/4*(ro^4 - ri^4); K = E_MPa*I/L; M = K*deg2rad(thMax);
    fprintf('Neck: I = %.2f mm^4, K = E*I/L = %.1f N*mm/rad (E = %g MPa ASSUMED)\n', I, K, E_MPa);
    fprintf('Moment to close %.1f N*mm -> tendon tension ~ %.2f N; outer-fibre strain %.0f %% (linear model is rough here)\n', ...
        M, M/d, 100*ro*deg2rad(thMax)/L);
    R.(['joint_' strrep(nm,'|','_')]) = struct('pivot_z',zp,'neck_L',L,'neck_ro',ro, ...
        'V_deg',J(k).V,'closure_deg',thClose(k,:),'span0',L0(1),'spanClosed',Lc(1), ...
        'compression',L0(1)-Lc(1),'momentArm',d,'K',K,'tension',M/d);
end

% figure: tendon length change vs angle (joint 9|10)
tt = linspace(0, thClose(1,1), 60); Dh = zeros(numel(tt),3); Dc = Dh;
L0 = tendonLengths(A,B,zJ,neck(2).L,0,planeAz,tendonAz,'hinge');
for i = 1:numel(tt)
    Dh(i,:) = tendonLengths(A,B,zJ,neck(2).L,deg2rad(tt(i)),planeAz,tendonAz,'hinge') - L0;
    Dc(i,:) = tendonLengths(A,B,zJ,neck(2).L,deg2rad(tt(i)),planeAz,tendonAz,'cc') - L0;
end
figure('Name','Tendon length vs bend'); hold on; grid on;
plot(tt, Dh(:,1), 'b-', tt, Dh(:,2), 'r-', 'LineWidth', 1.5);
plot(tt, Dc(:,1), 'b--', tt, Dc(:,2), 'r--');
plot(tt, -R.joint_9_10.momentArm*deg2rad(tt), 'k:', 'LineWidth', 1.2);
legend('T1 hinge','T2 = T3 hinge','T1 bending neck','T2 = T3 bending neck','small-angle -d\theta','Location','southwest');
xlabel('joint 9|10 bend \theta (deg)'); ylabel('change in tendon span (mm)');
title('Tendon span across joint 9|10');
saveIf(saveFigs,'fig4_tendon_vs_angle.png');

R.axis = ax; R.necks = neck; R.boreRadius = ri;
R.seg10 = struct('z',[zLow zJ],'height',zJ-zLow,'volume',vol10,'mass_g',vol10*rho,'hole',H10);
R.seg9  = struct('z',[zJ zHigh],'height',zHigh-zJ,'volume',vol9,'mass_g',vol9*rho,'hole',H9);
R.wedges = J;
end

% =====================================================================
%                          local functions
% =====================================================================
function [V1,V2,V3] = readBinarySTL(f)
fid = fopen(f,'r');
if fid < 0, error('Cannot open %s', f); end
fread(fid, 80, 'uint8=>uint8');
n = fread(fid, 1, 'uint32');
raw = fread(fid, [12 n], '12*float32=>double', 2);   % skip 2-byte attribute
fclose(fid);
if size(raw,2) ~= n, error('Not a binary STL (or truncated).'); end
V1 = raw(4:6,:)'; V2 = raw(7:9,:)'; V3 = raw(10:12,:)';
end

function [P1,P2] = sliceTri(V1,V2,V3,p0,n)
% intersect every triangle with the plane (point p0, normal n): one segment each
d1 = (V1 - p0)*n(:); d2 = (V2 - p0)*n(:); d3 = (V3 - p0)*n(:);
e12 = d1.*d2 < 0; e23 = d2.*d3 < 0; e31 = d3.*d1 < 0;
X12 = V1 + (d1./(d1-d2)).*(V2-V1);
X23 = V2 + (d2./(d2-d3)).*(V3-V2);
X31 = V3 + (d3./(d3-d1)).*(V1-V3);
a = e12 & e23; b = e12 & e31; c = e23 & e31;
P1 = [X12(a,:); X12(b,:); X23(c,:)];
P2 = [X23(a,:); X31(b,:); X31(c,:)];
end

function P = horizSlicePts(V1,V2,V3,z)
m = min([V1(:,3) V2(:,3) V3(:,3)],[],2) < z & max([V1(:,3) V2(:,3) V3(:,3)],[],2) > z;
[P1,P2] = sliceTri(V1(m,:),V2(m,:),V3(m,:),[0 0 z],[0 0 1]);
P = [P1;P2];
end

function [Rs,Zs] = planeSlice(V1,V2,V3,ax,azDeg)
a = deg2rad(azDeg); u = [cos(a) sin(a) 0]; n = [-sin(a) cos(a) 0];
p0 = [ax 0];
[P1,P2] = sliceTri(V1,V2,V3,p0,n);
Rs = [(P1-p0)*u(:), (P2-p0)*u(:)];
Zs = [P1(:,3), P2(:,3)];
end

function z = vertCross(Rs,Zs,r)
% heights where the vertical line r = const crosses the profile
m = (Rs(:,1)-r).*(Rs(:,2)-r) < 0;
t = (r - Rs(m,1))./(Rs(m,2)-Rs(m,1));
z = sort(Zs(m,1) + t.*(Zs(m,2)-Zs(m,1)));
end

function r = horzCross(Rs,Zs,z)
m = (Zs(:,1)-z).*(Zs(:,2)-z) < 0;
t = (z - Zs(m,1))./(Zs(m,2)-Zs(m,1));
r = sort(Rs(m,1) + t.*(Rs(m,2)-Rs(m,1)));
end

function W = fitWedge(Rs,Zs,zj,rr)
lo = zeros(size(rr)); hi = lo;
for k = 1:numel(rr)
    z = vertCross(Rs,Zs,rr(k));
    lo(k) = max(z(z < zj));      % top face of the lower segment
    hi(k) = min(z(z > zj));      % bottom face of the upper segment
end
pL = polyfit(rr,lo,1); pU = polyfit(rr,hi,1);
W.pLow = pL; W.pUp = pU;
W.aLow = atand(-pL(1)); W.aUp = atand(pU(1)); W.V = W.aLow + W.aUp;
W.rApex = (pL(2)-pU(2))/(pU(1)-pL(1)); W.zApex = polyval(pL,W.rApex);
W.err = max([abs(polyval(pL,rr)-lo), abs(polyval(pU,rr)-hi)]);
W.name = '';
end

function H = findHole(Rs,Zs,z0,z1)
zz = z0:0.02:z1; rows = [];
for z = zz
    r = horzCross(Rs,Zs,z); r = r(r > 3);
    if numel(r) == 4, rows(end+1,:) = [z, (r(2)+r(3))/2, r(3)-r(2)]; end %#ok<AGROW>
end
H.z = rows(:,1); H.r = rows(:,2); H.dia = mean(rows(:,3));
p = polyfit(H.z, H.r, 1); H.tilt = atand(-p(1));
end

function V = segVolume(V1,V2,V3,z0,z1,ax)
% integrate the area of horizontal sections (0.1 mm steps). Each section
% segment is oriented with the STL's outward normal on its right, so the
% shoelace sum counts outer loops positive and holes (bore, tendon holes) negative.
dz = 0.1; V = 0;
for z = (z0+dz/2):dz:z1
    m = min([V1(:,3) V2(:,3) V3(:,3)],[],2) < z & max([V1(:,3) V2(:,3) V3(:,3)],[],2) > z;
    [P1,P2] = sliceTriWithNormal(V1(m,:),V2(m,:),V3(m,:),z);
    A = 0.5*sum((P1(:,1)-ax(1)).*(P2(:,2)-ax(2)) - (P2(:,1)-ax(1)).*(P1(:,2)-ax(2)));
    V = V + A*dz;
end
end

function [P1,P2] = sliceTriWithNormal(V1,V2,V3,z)
[P1,P2] = sliceTri(V1,V2,V3,[0 0 z],[0 0 1]);
% normals of the same triangles in the same order as sliceTri returns them
d1 = V1(:,3)-z; d2 = V2(:,3)-z; d3 = V3(:,3)-z;
e12 = d1.*d2<0; e23 = d2.*d3<0; e31 = d3.*d1<0;
n = cross(V2-V1, V3-V1, 2);
N = [n(e12&e23,:); n(e12&e31,:); n(e23&e31,:)];
t = P2 - P1;
s = t(:,1).*N(:,2) - t(:,2).*N(:,1);   % > 0 means the normal is on the left: flip
flip = s > 0;
tmp = P1(flip,:); P1(flip,:) = P2(flip,:); P2(flip,:) = tmp;
end

function P = densify(Rs,Zs,h)
P = [];
for k = 1:size(Rs,1)
    L = hypot(diff(Rs(k,:)), diff(Zs(k,:)));
    t = linspace(0,1,max(2,ceil(L/h)+1))';
    P = [P; Rs(k,1)+t*diff(Rs(k,:)), Zs(k,1)+t*diff(Zs(k,:))]; %#ok<AGROW>
end
end

function Q = moveUpper(P, th, zj, L, model)
% place points of the upper segment after the joint bends by th (rad) toward +r
c = cos(th); s = sin(th); Rcw = [c s; -s c];   % clockwise in the (r,z) plane
if strcmp(model,'hinge')
    Q = (Rcw*(P - [0 zj])')' + [0 zj];
else   % neck = constant-curvature arc of length L centred on zj
    zs = zj - L/2; ze = zj + L/2;
    if th == 0, dx = 0; dz = L; else, dx = L/th*(1-c); dz = L/th*s; end
    Q = (Rcw*(P - [0 ze])')' + [dx zs+dz];
end
end

function in = insideProfile(P, Rs, Zs)
% even-odd test: is each point inside the material of the 2-D profile?
in = false(size(P,1),1);
for i0 = 1:500:size(P,1)
    idx = i0:min(i0+499,size(P,1));
    px = P(idx,1); pz = P(idx,2);
    z0 = Zs(:,1)'; z1 = Zs(:,2)'; r0 = Rs(:,1)'; r1 = Rs(:,2)';
    cr = (z0 - pz).*(z1 - pz) < 0;
    xr = r0 + (pz - z0)./(z1 - z0).*(r1 - r0);
    in(idx) = mod(sum(cr & (xr > px), 2), 2) == 1;
end
end

function [thDeg, where] = closeAngle(upPts, loPts, zj, L, model, Rs, Zs, rCut)
% smallest bend at which the upper segment overlaps the lower one (bisection)
hit = @(th) overlap(upPts, loPts, th, zj, L, model, Rs, Zs, rCut);
a = 0; b = deg2rad(80);
for k = 1:35
    m = (a+b)/2;
    if hit(m), b = m; else, a = m; end
end
thDeg = rad2deg(b);
[~, where] = overlap(upPts, loPts, b + 1e-3, zj, L, model, Rs, Zs, rCut);
end

function [tf, where] = overlap(upPts, loPts, th, zj, L, model, Rs, Zs, rCut)
% (a) moved upper-segment points inside the lower segment's material
Q = moveUpper(upPts, th, zj, L, model);
inA = insideProfile(Q, Rs, Zs) & Q(:,2) < zj & Q(:,1) > rCut;
% (b) lower-segment points inside the moved upper segment: move them back instead
Qb = invMoveUpper(loPts, th, zj, L, model);
inB = insideProfile(Qb, Rs, Zs) & Qb(:,2) > zj & Qb(:,1) > rCut;
tf = any(inA) || any(inB);
where = [NaN NaN];
if any(inA), where = mean(Q(inA,:),1); elseif any(inB), where = mean(loPts(inB,:),1); end
end

function P = invMoveUpper(Q, th, zj, L, model)
c = cos(th); s = sin(th); Rccw = [c -s; s c];
if strcmp(model,'hinge')
    P = (Rccw*(Q - [0 zj])')' + [0 zj];
else
    zs = zj - L/2; ze = zj + L/2;
    if th == 0, dx = 0; dz = L; else, dx = L/th*(1-c); dz = L/th*s; end
    P = (Rccw*(Q - [dx zs+dz])')' + [0 ze];
end
end

function Lj = tendonLengths(A, B, zp, L, th, phiDeg, alphaDeg, model)
% 3-D span of each tendon between hole exit A (lower seg) and hole entry B
% (upper seg) after the joint bends by th toward direction phi.
% A, B are given as (r, z) in the fin plane; each tendon j sits at alpha_j.
u = [cosd(phiDeg) sind(phiDeg) 0]; n = cross([0 0 1], u);
Rn = rodrigues(n, th);
Lj = zeros(1, numel(alphaDeg));
for j = 1:numel(alphaDeg)
    e = [cosd(alphaDeg(j)) sind(alphaDeg(j)) 0];
    Aj = A(1)*e + [0 0 A(2)]; Bj = B(1)*e + [0 0 B(2)];
    if strcmp(model,'hinge')
        P = [0 0 zp]; Bp = P + (Rn*(Bj - P)')';
    else
        s0 = [0 0 zp-L/2]; top = [0 0 zp+L/2];
        if th == 0, d = [0 0 L]; else, d = (L/th)*((1-cos(th))*u + sin(th)*[0 0 1]); end
        Bp = s0 + d + (Rn*(Bj - top)')';
    end
    Lj(j) = norm(Bp - Aj);
end
end

function Rm = rodrigues(k, th)
k = k/norm(k);
K = [0 -k(3) k(2); k(3) 0 -k(1); -k(2) k(1) 0];
Rm = eye(3) + sin(th)*K + (1-cos(th))*K*K;
end

function xline_(x)
yl = ylim; plot([x x], yl, 'r:');
end

function saveIf(flag, name)
if flag, print(gcf, name, '-dpng', '-r120'); end
end