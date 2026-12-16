function validate_train
% Independent boundary-value solution and closed-loop replay.
t = linspace(0,10,1001);
current = @(z) max(-2,min(2,-(10*z(2)+z(4))/0.6));
ode = @(s,z) [z(2); current(z)-.5*z(2)-.1*z(2)^2; 0; ...
    -10*current(z)-z(3)+(.5+.2*z(2))*z(4)];
bc = @(a,b) [a(1:2); b(3:4)-2000*(b(1:2)-[10;0])];
sol = bvp4c(ode,bc,bvpinit(t,zeros(4,1)), ...
    bvpset('RelTol',1e-7,'AbsTol',1e-9,'NMax',50000));
assert(norm(bc(sol.y(:,1),sol.y(:,end))) < 1e-6)
opts = odeset('RelTol',1e-9,'AbsTol',1e-11,'MaxStep',.02);
P = ode45(@(s,p) riccati(p,deval(sol,s)),[10 0],reshape(40*eye(2),4,1),opts);
for initial = [0,-1]
    [~,x] = ode45(@(s,x) plant(x,deval(sol,s),deval(P,s),initial~=0),t,[initial;0],opts);
    if initial==0
        assert(max(abs(x'-deval(sol,t,1:2)),[],'all')<1e-5)
    end
    fprintf('Offset %g: x %.8f v %.8f\n',initial,x(end,:))
    assert(abs(x(end,1)-10)<.01 && abs(x(end,2))<.005)
end
end

function dp = riccati(p,z)
A = [0 1;0 -.5-.2*z(2)];
P = reshape(p,2,2);
dp = reshape(-A'*P-P*A-4*eye(2)+P(:,2)*P(2,:)/2,4,1);
end

function dx = plant(x,z,p,closed)
feed = max(-2,min(2,-(10*z(2)+z(4))/(2*.3)));
u = max(-2,min(2,feed-closed*p([2 4])'*(x-z(1:2))/2));
dx = [x(2);u-.5*x(2)-.1*x(2)^2];
end
