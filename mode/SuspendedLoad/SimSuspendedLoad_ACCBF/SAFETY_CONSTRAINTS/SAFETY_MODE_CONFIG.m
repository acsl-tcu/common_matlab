function c=SAFETY_MODE_CONFIG(mode)
switch mode
 case 0,c=CONFIG_M00();
 case 1,c=CONFIG_M01();
 case 2,c=CONFIG_M02();
 case 3,c=CONFIG_M03();
 case 4,c=CONFIG_M04();
 case 5,c=CONFIG_M05();
 case 6,c=CONFIG_M06();
 otherwise,error('Unknown mode');
end
end
