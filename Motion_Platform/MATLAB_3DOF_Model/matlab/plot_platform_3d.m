function plot_platform_3d(out, P, ax)
% PLOT_PLATFORM_3D  Draw base rails, fixed-length legs and moving triangle.
if nargin < 3 || isempty(ax), figure; ax = axes; end
cla(ax); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
view(ax, 35, 22);
xlabel(ax,'X (m)'); ylabel(ax,'Y (m)'); zlabel(ax,'Z (m)');
title(ax,'3-DOF fixed-leg / radial-slider platform');

alpha = P.railAngles(:);
r1 = P.r1;
baseR = max([P.r2 + P.sliderMax, r1, 0.45]);

% Base plane and radial rails
for i=1:3
    u = [cos(alpha(i)); sin(alpha(i)); 0];
    q0 = -0.03*u; q1 = (P.r2+P.sliderMax+0.03)*u;
    plot3(ax,[q0(1) q1(1)],[q0(2) q1(2)],[0 0], ...
        'k-','LineWidth',1.4);
end

% Upper moving triangle
B = out.upperJoints;
idx = [1 2 3 1];
plot3(ax,B(1,idx),B(2,idx),B(3,idx),'b-','LineWidth',3);
plot3(ax,B(1,:),B(2,:),B(3,:),'bo','MarkerFaceColor','b');

% Centre reference and vertical axis
plot3(ax,[0 0],[0 0],[0 out.zc],'k:');
plot3(ax,0,0,out.zc,'ko','MarkerFaceColor','y','MarkerSize',7);

% Legs and slider feet
for i=1:3
    if all(isfinite(out.lowerFeet(:,i)))
        A = out.lowerFeet(:,i);
        plot3(ax,[A(1) B(1,i)],[A(2) B(2,i)],[A(3) B(3,i)], ...
            'r-','LineWidth',2.5);
        plot3(ax,A(1),A(2),A(3),'rs','MarkerFaceColor','r');
        text(ax,A(1),A(2),A(3),sprintf('  S%d',i));
    end
end

% Set view limits with a little margin
lim = baseR + 0.15;
xlim(ax,[-lim lim]); ylim(ax,[-lim lim]);
zlim(ax,[0 max(P.L+0.1,out.zc+r1+0.15)]);
legend(ax,{'Base rails','Moving platform','Upper joints','Centre axis', ...
    'Centre','Legs','Slider feet'},'Location','northeastoutside');
hold(ax,'off');
end
