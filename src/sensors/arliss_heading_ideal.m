function h = arliss_heading_ideal(psi_deg, P)
%ARLISS_HEADING_IDEAL 真方位 psi から BNO055 相当の磁北基準 heading [0,360)
%#codegen
h = mod(psi_deg - P.declination_deg, 360);
end
