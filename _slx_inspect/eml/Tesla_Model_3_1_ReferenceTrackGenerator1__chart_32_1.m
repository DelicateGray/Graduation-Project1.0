function [y0_ref,y_ref,ye_ref] = fcn(x0,decision_result)


global Predictive_Horizon
global pind

if pind==11
    pind=1;
end

y0_ref = zeros(16,1);
y_ref  = zeros(16*(50-1),1);
ye_ref = zeros(11,1);

X0 = x0(1);
Y0 = x0(2);
fai0 = x0(3);
Vx0=x0(4);

trajectory_x=decision_result(1:60);
trajectory_y=decision_result(61:120);
trajectory_fai=decision_result(121:180);
trajectory_vx=decision_result(181:240);

reference_x=trajectory_x(pind:pind+Predictive_Horizon);
reference_y=trajectory_y(pind:pind+Predictive_Horizon);
reference_fai=trajectory_fai(pind:pind+Predictive_Horizon);
reference_vx=trajectory_vx(pind:pind+Predictive_Horizon);


X_ref=zeros(Predictive_Horizon,1);
Y_ref=zeros(Predictive_Horizon,1);
head_ref=zeros(Predictive_Horizon,1);
vx_ref=zeros(Predictive_Horizon,1);

y_ref_2D=zeros(16,Predictive_Horizon-1);

for i=1:1:Predictive_Horizon
    X_ref(i)=reference_x(i);
    Y_ref(i)=reference_y(i);
    head_ref(i)=reference_fai(i);
    vx_ref(i)=reference_vx(i);

    if i==Predictive_Horizon
        ye_ref=[X_ref(i);Y_ref(i);head_ref(i);vx_ref(i);0;0;0;0;0;0;0];
    else
        y_ref_2D(:,i)=[X_ref(i);Y_ref(i);head_ref(i);vx_ref(i);0;0;0;0;0;0;0;0;0;0;0;0];
    end
end
a=reshape(y_ref_2D,[],1);
y_ref(:,1)=a(:,1);
y0_ref=[x0;0;0;0;0;0;0;0;0;0;0];

pind=pind+1;

end



