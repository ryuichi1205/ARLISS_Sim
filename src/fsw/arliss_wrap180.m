function a = arliss_wrap180(a)
%ARLISS_WRAP180 角度を -180..180 に正規化（navigation.cpp wrap180 の写し。180 はそのまま）
%#codegen
while a > 180
    a = a - 360;
end
while a < -180
    a = a + 360;
end
end
