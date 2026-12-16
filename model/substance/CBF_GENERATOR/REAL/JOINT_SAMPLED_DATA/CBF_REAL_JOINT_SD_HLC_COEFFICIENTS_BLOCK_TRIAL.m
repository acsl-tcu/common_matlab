function coefficients=CBF_REAL_JOINT_SD_HLC_COEFFICIENTS_BLOCK_TRIAL(x,p,rr,F,F2,F4)
% OFFLINE block-size experiment; arithmetic identical to frozen source.
% Exact coefficient DAG in physical input coordinates (T, tau_x, tau_y, tau_z).
% Emitted offline from the same Leibniz derivative recurrences as d1ResidualJet.
% No residual-node evaluation or online interpolation. The INIT conversion
% maps these physical monomial coefficients to normalized input coordinates.
% The numbered intermediate names denote generated common subexpressions.
rotation=coefficientRotation(x(4:6));
omegaX=x(10);omegaY=x(11);omegaZ=x(12);
cableOmegaX=x(22);cableOmegaY=x(23);cableOmegaZ=x(24);
cableX=x(19);cableY=x(20);cableZ=x(21);
inertiaX=p.J(1);inertiaY=p.J(2);inertiaZ=p.J(3);
totalMass=p.m+p.ml;massLength=p.m*p.L;gravity=p.g;
loadPositionX=x(13);loadPositionY=x(14);loadPositionZ=x(15);
loadVelocityX=x(16);loadVelocityY=x(17);loadVelocityZ=x(18);
verticalReferenceConstant=rr(3,3)+F*(rr(3,1:2)'-x([15 18]));
horizontalXReferenceConstant=rr(1,7)+F2*rr(1,1:6)';
horizontalYReferenceConstant=rr(2,7)+F2*rr(2,1:6)';
yawReferenceConstant=rr(4,3)+F4*(rr(4,1:2)'-[x(6);0]);
yawRateGain=F4(2);
rotation11=rotation(1,1);
rotation12=rotation(1,2);
rotation13=rotation(1,3);
rotation21=rotation(2,1);
rotation22=rotation(2,2);
rotation23=rotation(2,3);
rotation31=rotation(3,1);
rotation32=rotation(3,2);
rotation33=rotation(3,3);
horizontalGain1=F2(1);
horizontalGain2=F2(2);
horizontalGain3=F2(3);
horizontalGain4=F2(4);
horizontalGain5=F2(5);
horizontalGain6=F2(6);
[coefficientTerm0019,coefficientTerm0020,coefficientTerm0021,coefficientTerm0022,coefficientTerm0023,coefficientTerm0024, ...
    coefficientTerm0091,coefficientTerm0092,coefficientTerm0093,coefficientTerm0094,coefficientTerm0095,coefficientTerm0096, ...
    coefficientTerm0097,coefficientTerm0098,coefficientTerm0099,coefficientTerm0271,coefficientTerm0272,coefficientTerm0273, ...
    coefficientTerm0274,coefficientTerm0275,coefficientTerm0276,coefficientTerm0277,coefficientTerm0278,coefficientTerm0279, ...
    coefficientTerm0280,coefficientTerm0286,coefficientTerm0287,coefficientTerm0288,coefficientTerm0291,coefficientTerm0294, ...
    coefficientTerm0297,coefficientTerm0298,coefficientTerm0299]=dagBlock01(inertiaX,omegaX,inertiaY,omegaY,inertiaZ,omegaZ, ...
    rotation12,rotation13,rotation11,rotation22,rotation23);
[coefficientTerm0300,coefficientTerm0303,coefficientTerm0306,coefficientTerm0309,coefficientTerm0312,coefficientTerm0315, ...
    coefficientTerm0318,coefficientTerm0319,coefficientTerm0322,coefficientTerm0324,coefficientTerm0327,coefficientTerm0329, ...
    coefficientTerm0332,coefficientTerm0334,coefficientTerm0337,coefficientTerm0339,coefficientTerm0342,coefficientTerm0344, ...
    coefficientTerm0347,coefficientTerm0349,coefficientTerm0352,coefficientTerm0354,coefficientTerm0357,coefficientTerm0359, ...
    coefficientTerm0362,coefficientTerm0364,coefficientTerm0394,coefficientTerm0395,coefficientTerm0396,coefficientTerm0397, ...
    coefficientTerm0398,coefficientTerm0399,coefficientTerm0400,coefficientTerm0401,coefficientTerm0402,coefficientTerm0406, ...
    coefficientTerm0407,coefficientTerm0408,coefficientTerm0412,coefficientTerm0417,coefficientTerm0418,coefficientTerm0419, ...
    coefficientTerm0422,coefficientTerm0423,coefficientTerm0426,coefficientTerm0427,coefficientTerm0428,coefficientTerm0433, ...
    coefficientTerm0434,coefficientTerm0435,coefficientTerm0436,coefficientTerm0441,coefficientTerm0442,coefficientTerm0443, ...
    coefficientTerm0446,coefficientTerm0447,coefficientTerm0450,coefficientTerm0451,coefficientTerm0452,coefficientTerm0457, ...
    coefficientTerm0458,coefficientTerm0459,coefficientTerm0460,coefficientTerm0465,coefficientTerm0466,coefficientTerm0467, ...
    coefficientTerm0470,coefficientTerm0471,coefficientTerm0474,coefficientTerm0475,coefficientTerm0476,coefficientTerm0481, ...
    coefficientTerm0482,coefficientTerm0483,coefficientTerm0501,coefficientTerm0504,coefficientTerm0506,coefficientTerm0508, ...
    coefficientTerm0509,coefficientTerm0511,coefficientTerm0513,coefficientTerm0514,coefficientTerm0516,coefficientTerm0518, ...
    coefficientTerm0519,coefficientTerm0521,coefficientTerm0523,coefficientTerm0524,coefficientTerm0526,coefficientTerm0528, ...
    coefficientTerm0529,coefficientTerm0530,coefficientTerm0531,coefficientTerm0532,coefficientTerm0533,coefficientTerm0534, ...
    coefficientTerm0535,coefficientTerm0536,coefficientTerm0537,coefficientTerm0538,coefficientTerm0539]=dagBlock02(coefficientTerm0298,coefficientTerm0299,coefficientTerm0286,rotation21,omegaX,rotation23, ...
    omegaY,coefficientTerm0287,rotation22,omegaZ,rotation32,coefficientTerm0288, ...
    rotation33,rotation31,coefficientTerm0023,coefficientTerm0024,coefficientTerm0019,coefficientTerm0020, ...
    coefficientTerm0021,coefficientTerm0022,rotation12,rotation13,rotation11,coefficientTerm0294, ...
    coefficientTerm0297,coefficientTerm0291,coefficientTerm0097,coefficientTerm0098,coefficientTerm0099,coefficientTerm0091, ...
    coefficientTerm0092,coefficientTerm0093,coefficientTerm0094,coefficientTerm0095,coefficientTerm0096);
[coefficientTerm0655,coefficientTerm0656,coefficientTerm0657,coefficientTerm0658,coefficientTerm0659,coefficientTerm0660, ...
    coefficientTerm0661,coefficientTerm0662,coefficientTerm0663,coefficientTerm0664,coefficientTerm0665,coefficientTerm0666, ...
    coefficientTerm0667,coefficientTerm0668,coefficientTerm0669,coefficientTerm0670,coefficientTerm0671,coefficientTerm0672, ...
    coefficientTerm0673,coefficientTerm0674,coefficientTerm0675,coefficientTerm0676,coefficientTerm0677,coefficientTerm0678, ...
    coefficientTerm0679,coefficientTerm0680,coefficientTerm0681,coefficientTerm0682,coefficientTerm0683,coefficientTerm0684, ...
    coefficientTerm0685,coefficientTerm0686,coefficientTerm0687,coefficientTerm0688,coefficientTerm0689,coefficientTerm0690, ...
    coefficientTerm0738,coefficientTerm0743,coefficientTerm0780,coefficientTerm0785,coefficientTerm0786,coefficientTerm0789, ...
    coefficientTerm0822,coefficientTerm0827,coefficientTerm0828,coefficientTerm0829,coefficientTerm0830,coefficientTerm0831, ...
    coefficientTerm0926,coefficientTerm0927,coefficientTerm0936,coefficientTerm0937,coefficientTerm0938,coefficientTerm0939, ...
    coefficientTerm0948,coefficientTerm0949,coefficientTerm0950,coefficientTerm0951,coefficientTerm0960,coefficientTerm0961]=dagBlock03(coefficientTerm0501,coefficientTerm0504,coefficientTerm0508,coefficientTerm0506,coefficientTerm0509,coefficientTerm0513, ...
    coefficientTerm0511,coefficientTerm0514,coefficientTerm0518,coefficientTerm0516,coefficientTerm0519,coefficientTerm0523, ...
    coefficientTerm0521,coefficientTerm0524,coefficientTerm0528,coefficientTerm0526,coefficientTerm0417,coefficientTerm0529, ...
    coefficientTerm0419,coefficientTerm0530,coefficientTerm0412,coefficientTerm0531,coefficientTerm0423,coefficientTerm0532, ...
    coefficientTerm0426,coefficientTerm0533,coefficientTerm0422,coefficientTerm0534,coefficientTerm0433,coefficientTerm0535, ...
    coefficientTerm0435,coefficientTerm0536,coefficientTerm0428,coefficientTerm0537,coefficientTerm0441,coefficientTerm0538, ...
    coefficientTerm0443,coefficientTerm0539,coefficientTerm0436,coefficientTerm0447,coefficientTerm0450,coefficientTerm0446, ...
    coefficientTerm0457,coefficientTerm0459,coefficientTerm0452,coefficientTerm0465,coefficientTerm0467,coefficientTerm0460, ...
    coefficientTerm0471,coefficientTerm0474,coefficientTerm0470,coefficientTerm0481,coefficientTerm0483,coefficientTerm0476, ...
    coefficientTerm0327,omegaZ,coefficientTerm0395,coefficientTerm0329,coefficientTerm0288,coefficientTerm0332, ...
    coefficientTerm0396,coefficientTerm0334,coefficientTerm0286,coefficientTerm0322,coefficientTerm0394,coefficientTerm0324, ...
    omegaX,omegaY,coefficientTerm0287,coefficientTerm0342,coefficientTerm0398,coefficientTerm0344, ...
    coefficientTerm0347,coefficientTerm0399,coefficientTerm0349,coefficientTerm0337,coefficientTerm0397,coefficientTerm0339, ...
    coefficientTerm0357,coefficientTerm0401,coefficientTerm0359,coefficientTerm0362,coefficientTerm0402,coefficientTerm0364, ...
    coefficientTerm0352,coefficientTerm0400,coefficientTerm0354,coefficientTerm0418,coefficientTerm0427,coefficientTerm0434, ...
    coefficientTerm0442,coefficientTerm0451,coefficientTerm0458,coefficientTerm0466,coefficientTerm0475,coefficientTerm0482, ...
    coefficientTerm0271,coefficientTerm0272,coefficientTerm0273,coefficientTerm0274,coefficientTerm0275,coefficientTerm0276, ...
    rotation11,coefficientTerm0277,coefficientTerm0278,coefficientTerm0279,coefficientTerm0280,rotation12, ...
    rotation21,rotation22,rotation31,rotation32,coefficientTerm0094,coefficientTerm0291, ...
    coefficientTerm0095,coefficientTerm0096,coefficientTerm0294,coefficientTerm0406,coefficientTerm0407,coefficientTerm0408, ...
    coefficientTerm0300,coefficientTerm0303,coefficientTerm0309,coefficientTerm0312);
[coefficientTerm1140,coefficientTerm1143,coefficientTerm1164,coefficientTerm1167,coefficientTerm1188,coefficientTerm1191, ...
    coefficientTerm1204,coefficientTerm1208,coefficientTerm1222,coefficientTerm1226,coefficientTerm1240,coefficientTerm1244, ...
    coefficientTerm1362,coefficientTerm1363,coefficientTerm1364,coefficientTerm1365,coefficientTerm1374,coefficientTerm1375, ...
    coefficientTerm1376,coefficientTerm1377,coefficientTerm1386,coefficientTerm1387,coefficientTerm1388,coefficientTerm1389, ...
    coefficientTerm1393,coefficientTerm1397,coefficientTerm1401,coefficientTerm1414,coefficientTerm1415,coefficientTerm1416, ...
    coefficientTerm1417,coefficientTerm1421,coefficientTerm1425,coefficientTerm1429,coefficientTerm1433,coefficientTerm1437, ...
    coefficientTerm1441,coefficientTerm1469,coefficientTerm1470,coefficientTerm1471,coefficientTerm1478,coefficientTerm1479, ...
    coefficientTerm1480,coefficientTerm1481,coefficientTerm1484,coefficientTerm1485]=dagBlock04(coefficientTerm0789,coefficientTerm0926,coefficientTerm0786,coefficientTerm0927,coefficientTerm0830,coefficientTerm0936, ...
    coefficientTerm0829,coefficientTerm0937,coefficientTerm0831,coefficientTerm0938,coefficientTerm0828,coefficientTerm0939, ...
    coefficientTerm0021,coefficientTerm0322,coefficientTerm0022,coefficientTerm0394,coefficientTerm0324,coefficientTerm0318, ...
    coefficientTerm0327,coefficientTerm0319,coefficientTerm0395,coefficientTerm0329,coefficientTerm0337,coefficientTerm0397, ...
    coefficientTerm0339,coefficientTerm0342,coefficientTerm0398,coefficientTerm0344,coefficientTerm0352,coefficientTerm0400, ...
    coefficientTerm0354,coefficientTerm0357,coefficientTerm0401,coefficientTerm0359,coefficientTerm0743,coefficientTerm0950, ...
    coefficientTerm0951,coefficientTerm0949,coefficientTerm0738,coefficientTerm0948,coefficientTerm0785,coefficientTerm0961, ...
    coefficientTerm0780,coefficientTerm0960,coefficientTerm0827,coefficientTerm0822,coefficientTerm0658,omegaY, ...
    coefficientTerm0656,coefficientTerm0657,coefficientTerm0655,coefficientTerm0287,coefficientTerm0661,coefficientTerm0660, ...
    coefficientTerm0662,coefficientTerm0659,coefficientTerm0670,coefficientTerm0668,coefficientTerm0669,coefficientTerm0667, ...
    coefficientTerm0673,coefficientTerm0672,coefficientTerm0674,coefficientTerm0671,coefficientTerm0682,coefficientTerm0680, ...
    coefficientTerm0681,coefficientTerm0679,coefficientTerm0685,coefficientTerm0684,coefficientTerm0686,coefficientTerm0683, ...
    cableOmegaY,cableZ,cableOmegaZ,cableY,cableX,cableOmegaX, ...
    rotation33,rotation23,rotation13,massLength,coefficientTerm0315,coefficientTerm0306, ...
    coefficientTerm0297);
[coefficientTerm1486,coefficientTerm1494,coefficientTerm1526,coefficientTerm1527,coefficientTerm1528,coefficientTerm1610, ...
    coefficientTerm1611,coefficientTerm1612,coefficientTerm1613,coefficientTerm1614,coefficientTerm1615,coefficientTerm1616, ...
    coefficientTerm1617,coefficientTerm1618,coefficientTerm1619,coefficientTerm1620,coefficientTerm1621,coefficientTerm1628, ...
    coefficientTerm1636,coefficientTerm1644,coefficientTerm1671,coefficientTerm1673,coefficientTerm1675,coefficientTerm1694, ...
    coefficientTerm1695,coefficientTerm1696,coefficientTerm1709,coefficientTerm1710,coefficientTerm1711,coefficientTerm1712, ...
    coefficientTerm1714,coefficientTerm1715,coefficientTerm1716,coefficientTerm1722,coefficientTerm1723,coefficientTerm1724, ...
    coefficientTerm1725]=dagBlock05(coefficientTerm1480,coefficientTerm1484,coefficientTerm1481,coefficientTerm1485,cableOmegaX,coefficientTerm1425, ...
    coefficientTerm1437,cableOmegaY,coefficientTerm1421,coefficientTerm1433,coefficientTerm1401,coefficientTerm1416, ...
    coefficientTerm1397,coefficientTerm1417,coefficientTerm1393,coefficientTerm1415,coefficientTerm1479,cableZ, ...
    coefficientTerm1470,cableY,coefficientTerm1471,cableX,coefficientTerm1469,coefficientTerm0362, ...
    coefficientTerm0402,coefficientTerm0364,coefficientTerm0347,coefficientTerm0399,coefficientTerm0349,coefficientTerm0332, ...
    coefficientTerm0396,coefficientTerm0334,coefficientTerm0315,coefficientTerm0306,coefficientTerm0297,rotation33, ...
    coefficientTerm1429,rotation23,coefficientTerm1441,rotation13,coefficientTerm1414,cableOmegaZ, ...
    coefficientTerm1478);
[coefficientTerm1727,coefficientTerm1741,coefficientTerm1743,coefficientTerm1745,coefficientTerm1746,coefficientTerm1747, ...
    coefficientTerm1748,coefficientTerm1749,coefficientTerm1750,coefficientTerm1916,coefficientTerm1917,coefficientTerm1918, ...
    coefficientTerm1919,coefficientTerm1920,coefficientTerm1921,coefficientTerm1922,coefficientTerm1923,coefficientTerm1924, ...
    coefficientTerm1925,coefficientTerm1926,coefficientTerm1927,coefficientTerm1928,coefficientTerm1929,coefficientTerm1930, ...
    coefficientTerm1946,coefficientTerm1947,coefficientTerm1948,coefficientTerm1949,coefficientTerm1950,coefficientTerm1951, ...
    coefficientTerm1952,coefficientTerm1953,coefficientTerm1954,coefficientTerm1955,coefficientTerm1961,coefficientTerm1962, ...
    coefficientTerm1963,coefficientTerm1964,coefficientTerm1965]=dagBlock06(coefficientTerm1714,coefficientTerm1722,coefficientTerm1715,coefficientTerm1723,coefficientTerm1716,coefficientTerm1724, ...
    cableY,coefficientTerm1610,coefficientTerm1611,coefficientTerm1612,coefficientTerm1613,cableX, ...
    coefficientTerm1614,coefficientTerm1615,coefficientTerm1616,coefficientTerm1617,coefficientTerm1694,coefficientTerm1710, ...
    coefficientTerm1671,coefficientTerm1712,coefficientTerm1695,coefficientTerm1673,coefficientTerm1696,coefficientTerm1675, ...
    coefficientTerm0690,coefficientTerm0688,coefficientTerm0687,coefficientTerm0689,cableZ,coefficientTerm0678, ...
    coefficientTerm0676,coefficientTerm0675,coefficientTerm0677,coefficientTerm0666,coefficientTerm0664,coefficientTerm0663, ...
    coefficientTerm0665,coefficientTerm0362,coefficientTerm1397,coefficientTerm0402,coefficientTerm0364,coefficientTerm0347, ...
    coefficientTerm1401,coefficientTerm0399,coefficientTerm0349,coefficientTerm0332,coefficientTerm0396,coefficientTerm0334, ...
    coefficientTerm1393,coefficientTerm0315,coefficientTerm1425,coefficientTerm1437,coefficientTerm0306,coefficientTerm1429, ...
    coefficientTerm1441,coefficientTerm0297,coefficientTerm1421,coefficientTerm1433,coefficientTerm1486,rotation33, ...
    coefficientTerm1527,coefficientTerm1494,rotation23,coefficientTerm1528,rotation13,coefficientTerm1478, ...
    coefficientTerm1526,coefficientTerm1414,cableOmegaY,coefficientTerm1644,cableOmegaZ,coefficientTerm1636, ...
    coefficientTerm1725,coefficientTerm1628,coefficientTerm1709,coefficientTerm1711,cableOmegaX);
[coefficientTerm1966,coefficientTerm1986,coefficientTerm2134,coefficientTerm2152,coefficientTerm2172,coefficientTerm2192, ...
    coefficientTerm2194,coefficientTerm2195,coefficientTerm2196,coefficientTerm2197,coefficientTerm2198,coefficientTerm2199, ...
    coefficientTerm2200,coefficientTerm2201,coefficientTerm2202,coefficientTerm2203,coefficientTerm2204,coefficientTerm2205]=dagBlock07(coefficientTerm1951,coefficientTerm1961,coefficientTerm1952,coefficientTerm1962,coefficientTerm1953,coefficientTerm1963, ...
    coefficientTerm1954,coefficientTerm1964,coefficientTerm1955,coefficientTerm1965,cableOmegaX,coefficientTerm1636, ...
    coefficientTerm1747,coefficientTerm1748,coefficientTerm1725,coefficientTerm1727,cableOmegaY,coefficientTerm1628, ...
    coefficientTerm1745,coefficientTerm1746,coefficientTerm1709,coefficientTerm1711,coefficientTerm1416,coefficientTerm1494, ...
    coefficientTerm1528,coefficientTerm1417,coefficientTerm1486,coefficientTerm1527,coefficientTerm1478,coefficientTerm1526, ...
    coefficientTerm1415,coefficientTerm1947,coefficientTerm1948,coefficientTerm1429,coefficientTerm1470,coefficientTerm1441, ...
    coefficientTerm1425,coefficientTerm1471,coefficientTerm1437,coefficientTerm1421,coefficientTerm1433,coefficientTerm1469, ...
    coefficientTerm1401,coefficientTerm1614,coefficientTerm1615,coefficientTerm1616,coefficientTerm1617,coefficientTerm1397, ...
    coefficientTerm1618,coefficientTerm1619,coefficientTerm1620,coefficientTerm1621,coefficientTerm1393,coefficientTerm1610, ...
    coefficientTerm1611,coefficientTerm1612,coefficientTerm1613,coefficientTerm1949,coefficientTerm1950,cableZ, ...
    coefficientTerm1921,coefficientTerm1922,coefficientTerm1923,coefficientTerm1924,coefficientTerm1925,cableY, ...
    coefficientTerm1926,coefficientTerm1927,coefficientTerm1928,coefficientTerm1929,coefficientTerm1930,cableX, ...
    coefficientTerm1916,coefficientTerm1917,coefficientTerm1918,coefficientTerm1919,coefficientTerm1920);
[coefficientTerm2206,coefficientTerm2219,coefficientTerm2220,coefficientTerm2221,coefficientTerm2222,coefficientTerm2223, ...
    coefficientTerm2224,coefficientTerm2225,coefficientTerm2228,coefficientTerm2257,coefficientTerm2258,coefficientTerm2271, ...
    coefficientTerm2272,coefficientTerm2273,coefficientTerm2274,coefficientTerm2353,coefficientTerm2354,coefficientTerm2355, ...
    coefficientTerm2356,coefficientTerm2357,coefficientTerm2358,coefficientTerm2360,coefficientTerm2363,coefficientTerm2365, ...
    coefficientTerm2402,coefficientTerm2403,coefficientTerm2404,coefficientTerm2405,coefficientTerm2406,coefficientTerm2407, ...
    coefficientTerm2429,coefficientTerm2449,coefficientTerm2451,coefficientTerm2463,coefficientTerm2464,coefficientTerm2465, ...
    coefficientTerm2466,coefficientTerm2467,coefficientTerm2468]=dagBlock08(coefficientTerm2134,coefficientTerm2194,cableX,rotation13,cableY,rotation23, ...
    cableZ,rotation33,coefficientTerm1393,coefficientTerm1397,coefficientTerm1401,massLength, ...
    totalMass,gravity,coefficientTerm0297,coefficientTerm0306,coefficientTerm0315,coefficientTerm1421, ...
    coefficientTerm1433,coefficientTerm1425,coefficientTerm1437,coefficientTerm1429,coefficientTerm1441,coefficientTerm0332, ...
    coefficientTerm0396,coefficientTerm0334,coefficientTerm0347,coefficientTerm0399,coefficientTerm0349,coefficientTerm0362, ...
    coefficientTerm0402,coefficientTerm0364,coefficientTerm1478,coefficientTerm1526,coefficientTerm1486,coefficientTerm1527, ...
    coefficientTerm1494,coefficientTerm1528,coefficientTerm0666,coefficientTerm0664,coefficientTerm0663,coefficientTerm0665, ...
    coefficientTerm0678,coefficientTerm0676,coefficientTerm0675,coefficientTerm0677,coefficientTerm0690,coefficientTerm0688, ...
    coefficientTerm0687,coefficientTerm0689);
[coefficientTerm2551,coefficientTerm2552,coefficientTerm2553,coefficientTerm2554,coefficientTerm2555,coefficientTerm2556, ...
    coefficientTerm2559,coefficientTerm2565,coefficientTerm2595,coefficientTerm2597,coefficientTerm2600,coefficientTerm2602, ...
    coefficientTerm2651,coefficientTerm2652,coefficientTerm2653,coefficientTerm2654,coefficientTerm2655,coefficientTerm2656, ...
    coefficientTerm2696,coefficientTerm2697,coefficientTerm2698,coefficientTerm2699,coefficientTerm2724,coefficientTerm2725, ...
    coefficientTerm2726,coefficientTerm2727,coefficientTerm2729,coefficientTerm2730,coefficientTerm2731,coefficientTerm2732, ...
    coefficientTerm2733,coefficientTerm2735,coefficientTerm2736,coefficientTerm2737,coefficientTerm2738,coefficientTerm2739, ...
    coefficientTerm2740]=dagBlock09(coefficientTerm2465,coefficientTerm2467,coefficientTerm2466,coefficientTerm2468,coefficientTerm1494,rotation33, ...
    coefficientTerm1528,coefficientTerm2464,coefficientTerm2463,coefficientTerm1393,coefficientTerm1628,coefficientTerm1745, ...
    coefficientTerm1746,coefficientTerm1709,coefficientTerm1711,coefficientTerm1397,coefficientTerm1636,coefficientTerm1747, ...
    coefficientTerm1748,coefficientTerm1725,coefficientTerm1727,coefficientTerm1401,coefficientTerm1644,coefficientTerm1749, ...
    coefficientTerm1750,coefficientTerm1741,coefficientTerm1743,coefficientTerm1421,coefficientTerm1478,coefficientTerm1526, ...
    coefficientTerm1433,coefficientTerm1425,coefficientTerm1486,coefficientTerm1527,coefficientTerm1437,coefficientTerm1429, ...
    coefficientTerm1441,massLength,coefficientTerm2449,coefficientTerm2451,totalMass,coefficientTerm2429, ...
    cableX,cableY,coefficientTerm2353,coefficientTerm2354,coefficientTerm2355,coefficientTerm2356, ...
    coefficientTerm2357,coefficientTerm2257,coefficientTerm2258,coefficientTerm2219,coefficientTerm2220,coefficientTerm1365, ...
    coefficientTerm1363,coefficientTerm1362,coefficientTerm1364,coefficientTerm1208,coefficientTerm1204,coefficientTerm1140, ...
    coefficientTerm1143,coefficientTerm1377,coefficientTerm1375,coefficientTerm1374,coefficientTerm1376,coefficientTerm1226, ...
    coefficientTerm1222,coefficientTerm1164,coefficientTerm1167,cableZ,coefficientTerm1389,coefficientTerm1387, ...
    coefficientTerm1386,coefficientTerm1388,coefficientTerm1244,coefficientTerm1240,coefficientTerm1188,coefficientTerm1191, ...
    coefficientTerm0666,coefficientTerm0664,coefficientTerm0663,coefficientTerm0665,coefficientTerm0678,coefficientTerm0676, ...
    coefficientTerm0675,coefficientTerm0677,coefficientTerm0690,coefficientTerm0688,coefficientTerm0687,coefficientTerm0689, ...
    coefficientTerm0332,coefficientTerm0396,coefficientTerm0334,coefficientTerm0347,coefficientTerm0399,coefficientTerm0349);
[coefficientTerm2952,coefficientTerm2969,coefficientTerm2970,coefficientTerm2971,coefficientTerm2972,coefficientTerm2973, ...
    coefficientTerm2974,coefficientTerm2975,coefficientTerm2976,coefficientTerm2977,coefficientTerm2978,coefficientTerm2979, ...
    coefficientTerm2980]=dagBlock10(coefficientTerm2729,coefficientTerm2735,coefficientTerm2730,coefficientTerm2736,coefficientTerm2731,coefficientTerm2737, ...
    coefficientTerm2732,coefficientTerm2738,coefficientTerm2733,coefficientTerm2739,coefficientTerm0362,coefficientTerm1429, ...
    coefficientTerm0402,coefficientTerm0364,coefficientTerm1441,coefficientTerm2740,coefficientTerm2727,coefficientTerm2725, ...
    coefficientTerm2724,coefficientTerm0297,coefficientTerm1478,coefficientTerm1526,coefficientTerm0306,coefficientTerm1486, ...
    coefficientTerm1527,coefficientTerm0315,coefficientTerm1494,coefficientTerm1528,coefficientTerm1628,rotation13, ...
    coefficientTerm1745,coefficientTerm1746,coefficientTerm1709,coefficientTerm1711,coefficientTerm1636,rotation23, ...
    coefficientTerm1747,coefficientTerm1748,coefficientTerm1725,coefficientTerm1727,coefficientTerm1644,rotation33, ...
    coefficientTerm1749,coefficientTerm1750,coefficientTerm1741,coefficientTerm1743,coefficientTerm1393,coefficientTerm1946, ...
    coefficientTerm2196,coefficientTerm2198,coefficientTerm2197,coefficientTerm2195,coefficientTerm2152,coefficientTerm1397, ...
    coefficientTerm1966,coefficientTerm2200,coefficientTerm2202,coefficientTerm2201,coefficientTerm2199,coefficientTerm2172, ...
    coefficientTerm1401,coefficientTerm1986,coefficientTerm2204,coefficientTerm2206,coefficientTerm2205,coefficientTerm2203, ...
    coefficientTerm2192,coefficientTerm1421,coefficientTerm1433,coefficientTerm1425,coefficientTerm1437,massLength, ...
    coefficientTerm2726,totalMass,coefficientTerm2696,coefficientTerm2697,coefficientTerm2698,coefficientTerm2699);
[coefficientTerm2986,coefficientTerm2987,coefficientTerm2988,coefficientTerm2989,coefficientTerm2999,coefficientTerm3000, ...
    coefficientTerm3001,coefficientTerm3002,coefficientTerm3053,coefficientTerm3193,coefficientTerm3194,coefficientTerm3196, ...
    coefficientTerm3198,coefficientTerm3199,coefficientTerm3200,coefficientTerm3201,coefficientTerm3202,coefficientTerm3203, ...
    coefficientTerm3204,coefficientTerm3205,coefficientTerm3221,coefficientTerm3234,coefficientTerm3236,coefficientTerm3245, ...
    coefficientTerm3247,coefficientTerm3277,coefficientTerm3278,coefficientTerm3279,coefficientTerm3280,coefficientTerm3281, ...
    coefficientTerm3283,coefficientTerm3292,coefficientTerm3293]=dagBlock11(coefficientTerm2952,totalMass,cableX,coefficientTerm2969,coefficientTerm2970,coefficientTerm2971, ...
    coefficientTerm2972,coefficientTerm2973,coefficientTerm2974,coefficientTerm2975,coefficientTerm2976,coefficientTerm2977, ...
    coefficientTerm2978,coefficientTerm2979,coefficientTerm2980,cableY,coefficientTerm2551,coefficientTerm2552, ...
    coefficientTerm2553,coefficientTerm2554,coefficientTerm2555,coefficientTerm2556,coefficientTerm1393,coefficientTerm1397, ...
    coefficientTerm2353,coefficientTerm2354,coefficientTerm2355,coefficientTerm2356,coefficientTerm2357,coefficientTerm1421, ...
    coefficientTerm1433,coefficientTerm1425,coefficientTerm1437,coefficientTerm2257,coefficientTerm2258,coefficientTerm1478, ...
    coefficientTerm1526,coefficientTerm1486,coefficientTerm1527,coefficientTerm1628,coefficientTerm2219,coefficientTerm2220, ...
    coefficientTerm1745,coefficientTerm1746,coefficientTerm1709,coefficientTerm1711,coefficientTerm1636,coefficientTerm1747, ...
    coefficientTerm1748,coefficientTerm1725,coefficientTerm1727,rotation11,rotation21,coefficientTerm0300, ...
    coefficientTerm0291,coefficientTerm0337,coefficientTerm0397,coefficientTerm0339,coefficientTerm0322,coefficientTerm0394, ...
    coefficientTerm0324,verticalReferenceConstant,coefficientTerm2228,horizontalGain1,loadPositionX,horizontalGain2, ...
    loadVelocityX,coefficientTerm2221,horizontalGain3,coefficientTerm2222,coefficientTerm2271,horizontalGain4, ...
    coefficientTerm2272,coefficientTerm2358,horizontalGain5,coefficientTerm2402,coefficientTerm2360,coefficientTerm2404, ...
    coefficientTerm2403,coefficientTerm2597,horizontalGain6,coefficientTerm2651,coefficientTerm2559,coefficientTerm2595, ...
    coefficientTerm2653,coefficientTerm2652,horizontalXReferenceConstant,loadPositionY,loadVelocityY,coefficientTerm2223, ...
    coefficientTerm2224,coefficientTerm2273,coefficientTerm2274);
[coefficientTerm3313,coefficientTerm3314,coefficientTerm3315,coefficientTerm3316,coefficientTerm3317,coefficientTerm3319, ...
    coefficientTerm3323]=dagBlock12(coefficientTerm2363,horizontalGain5,coefficientTerm2405,coefficientTerm2365,coefficientTerm2407,coefficientTerm2406, ...
    coefficientTerm3292,coefficientTerm3293,coefficientTerm2602,horizontalGain6,coefficientTerm2654,coefficientTerm2565, ...
    coefficientTerm2600,coefficientTerm2656,coefficientTerm2655,coefficientTerm3199,coefficientTerm3198,coefficientTerm3203, ...
    coefficientTerm3205,coefficientTerm3200,coefficientTerm3053,horizontalYReferenceConstant,coefficientTerm3221,yawRateGain, ...
    coefficientTerm3245,yawReferenceConstant);
coefficients=zeros(4,25);
coefficients(1,1)=coefficientTerm3247;
coefficients(1,11)=coefficientTerm2225;
coefficients(2,1)=coefficientTerm3283;
coefficients(2,11)=coefficientTerm3277;
coefficients(2,12)=coefficientTerm3279;
coefficients(2,13)=coefficientTerm3278;
coefficients(2,14)=coefficientTerm3281;
coefficients(2,15)=coefficientTerm2989;
coefficients(2,16)=coefficientTerm2988;
coefficients(2,19)=coefficientTerm2986;
coefficients(2,20)=coefficientTerm2987;
coefficients(2,21)=coefficientTerm3280;
coefficients(2,22)=coefficientTerm3196;
coefficients(2,23)=coefficientTerm3194;
coefficients(2,25)=coefficientTerm3193;
coefficients(3,1)=coefficientTerm3319;
coefficients(3,11)=coefficientTerm3313;
coefficients(3,12)=coefficientTerm3315;
coefficients(3,13)=coefficientTerm3314;
coefficients(3,14)=coefficientTerm3317;
coefficients(3,15)=coefficientTerm3002;
coefficients(3,16)=coefficientTerm3001;
coefficients(3,19)=coefficientTerm2999;
coefficients(3,20)=coefficientTerm3000;
coefficients(3,21)=coefficientTerm3316;
coefficients(3,22)=coefficientTerm3204;
coefficients(3,23)=coefficientTerm3202;
coefficients(3,25)=coefficientTerm3201;
coefficients(4,1)=coefficientTerm3323;
coefficients(4,3)=coefficientTerm3236;
coefficients(4,4)=coefficientTerm3234;
end

function R=coefficientRotation(e)
a=e(1);b=e(2);c=e(3);R=[cos(c),-sin(c),0;sin(c),cos(c),0;0,0,1]*[cos(b),0,sin(b);0,1,0;-sin(b),0,cos(b)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
end



function [coefficientTerm0019,coefficientTerm0020,coefficientTerm0021,coefficientTerm0022,coefficientTerm0023,coefficientTerm0024, ...
    coefficientTerm0091,coefficientTerm0092,coefficientTerm0093,coefficientTerm0094,coefficientTerm0095,coefficientTerm0096, ...
    coefficientTerm0097,coefficientTerm0098,coefficientTerm0099,coefficientTerm0271,coefficientTerm0272,coefficientTerm0273, ...
    coefficientTerm0274,coefficientTerm0275,coefficientTerm0276,coefficientTerm0277,coefficientTerm0278,coefficientTerm0279, ...
    coefficientTerm0280,coefficientTerm0286,coefficientTerm0287,coefficientTerm0288,coefficientTerm0291,coefficientTerm0294, ...
    coefficientTerm0297,coefficientTerm0298,coefficientTerm0299]=dagBlock01(inertiaX,omegaX,inertiaY,omegaY,inertiaZ,omegaZ, ...
    rotation12,rotation13,rotation11,rotation22,rotation23)
coefficientTerm0001=inertiaX*omegaX;
coefficientTerm0002=inertiaY*omegaY;
coefficientTerm0003=inertiaZ*omegaZ;
coefficientTerm0004=coefficientTerm0003*omegaY;
coefficientTerm0005=coefficientTerm0002*omegaZ;
coefficientTerm0006=coefficientTerm0005*(-1);
coefficientTerm0007=coefficientTerm0004+coefficientTerm0006;
coefficientTerm0008=coefficientTerm0001*omegaZ;
coefficientTerm0009=coefficientTerm0003*omegaX;
coefficientTerm0010=coefficientTerm0009*(-1);
coefficientTerm0011=coefficientTerm0008+coefficientTerm0010;
coefficientTerm0012=coefficientTerm0002*omegaX;
coefficientTerm0013=coefficientTerm0001*omegaY;
coefficientTerm0014=coefficientTerm0013*(-1);
coefficientTerm0015=coefficientTerm0012+coefficientTerm0014;
coefficientTerm0016=coefficientTerm0007*(-1);
coefficientTerm0017=coefficientTerm0011*(-1);
coefficientTerm0018=coefficientTerm0015*(-1);
coefficientTerm0019=1/inertiaX;
coefficientTerm0020=coefficientTerm0016/inertiaX;
coefficientTerm0021=1/inertiaY;
coefficientTerm0022=coefficientTerm0017/inertiaY;
coefficientTerm0023=1/inertiaZ;
coefficientTerm0024=coefficientTerm0018/inertiaZ;
coefficientTerm0025=coefficientTerm0019*inertiaX;
coefficientTerm0026=coefficientTerm0020*inertiaX;
coefficientTerm0027=coefficientTerm0021*inertiaY;
coefficientTerm0028=coefficientTerm0022*inertiaY;
coefficientTerm0029=coefficientTerm0023*inertiaZ;
coefficientTerm0030=coefficientTerm0024*inertiaZ;
coefficientTerm0031=coefficientTerm0029*omegaY;
coefficientTerm0032=coefficientTerm0030*omegaY;
coefficientTerm0033=coefficientTerm0027*omegaZ;
coefficientTerm0034=coefficientTerm0028*omegaZ;
coefficientTerm0035=coefficientTerm0033*(-1);
coefficientTerm0036=coefficientTerm0034*(-1);
coefficientTerm0037=coefficientTerm0032+coefficientTerm0036;
coefficientTerm0038=coefficientTerm0025*omegaZ;
coefficientTerm0039=coefficientTerm0026*omegaZ;
coefficientTerm0040=coefficientTerm0029*omegaX;
coefficientTerm0041=coefficientTerm0030*omegaX;
coefficientTerm0042=coefficientTerm0040*(-1);
coefficientTerm0043=coefficientTerm0041*(-1);
coefficientTerm0044=coefficientTerm0039+coefficientTerm0043;
coefficientTerm0045=coefficientTerm0027*omegaX;
coefficientTerm0046=coefficientTerm0028*omegaX;
coefficientTerm0047=coefficientTerm0025*omegaY;
coefficientTerm0048=coefficientTerm0026*omegaY;
coefficientTerm0049=coefficientTerm0047*(-1);
coefficientTerm0050=coefficientTerm0048*(-1);
coefficientTerm0051=coefficientTerm0046+coefficientTerm0050;
coefficientTerm0052=coefficientTerm0003*coefficientTerm0021;
coefficientTerm0053=coefficientTerm0003*coefficientTerm0022;
coefficientTerm0054=coefficientTerm0002*coefficientTerm0023;
coefficientTerm0055=coefficientTerm0002*coefficientTerm0024;
coefficientTerm0056=coefficientTerm0054*(-1);
coefficientTerm0057=coefficientTerm0055*(-1);
coefficientTerm0058=coefficientTerm0053+coefficientTerm0057;
coefficientTerm0059=coefficientTerm0001*coefficientTerm0023;
coefficientTerm0060=coefficientTerm0001*coefficientTerm0024;
coefficientTerm0061=coefficientTerm0003*coefficientTerm0019;
coefficientTerm0062=coefficientTerm0003*coefficientTerm0020;
coefficientTerm0063=coefficientTerm0061*(-1);
coefficientTerm0064=coefficientTerm0062*(-1);
coefficientTerm0065=coefficientTerm0060+coefficientTerm0064;
coefficientTerm0066=coefficientTerm0002*coefficientTerm0019;
coefficientTerm0067=coefficientTerm0002*coefficientTerm0020;
coefficientTerm0068=coefficientTerm0001*coefficientTerm0021;
coefficientTerm0069=coefficientTerm0001*coefficientTerm0022;
coefficientTerm0070=coefficientTerm0068*(-1);
coefficientTerm0071=coefficientTerm0069*(-1);
coefficientTerm0072=coefficientTerm0067+coefficientTerm0071;
coefficientTerm0073=coefficientTerm0035+coefficientTerm0052;
coefficientTerm0074=coefficientTerm0037+coefficientTerm0058;
coefficientTerm0075=coefficientTerm0031+coefficientTerm0056;
coefficientTerm0076=coefficientTerm0042+coefficientTerm0059;
coefficientTerm0077=coefficientTerm0044+coefficientTerm0065;
coefficientTerm0078=coefficientTerm0038+coefficientTerm0063;
coefficientTerm0079=coefficientTerm0049+coefficientTerm0066;
coefficientTerm0080=coefficientTerm0051+coefficientTerm0072;
coefficientTerm0081=coefficientTerm0045+coefficientTerm0070;
coefficientTerm0082=coefficientTerm0075*(-1);
coefficientTerm0083=coefficientTerm0074*(-1);
coefficientTerm0084=coefficientTerm0073*(-1);
coefficientTerm0085=coefficientTerm0078*(-1);
coefficientTerm0086=coefficientTerm0077*(-1);
coefficientTerm0087=coefficientTerm0076*(-1);
coefficientTerm0088=coefficientTerm0081*(-1);
coefficientTerm0089=coefficientTerm0080*(-1);
coefficientTerm0090=coefficientTerm0079*(-1);
coefficientTerm0091=coefficientTerm0082/inertiaX;
coefficientTerm0092=coefficientTerm0083/inertiaX;
coefficientTerm0093=coefficientTerm0084/inertiaX;
coefficientTerm0094=coefficientTerm0085/inertiaY;
coefficientTerm0095=coefficientTerm0086/inertiaY;
coefficientTerm0096=coefficientTerm0087/inertiaY;
coefficientTerm0097=coefficientTerm0088/inertiaZ;
coefficientTerm0098=coefficientTerm0089/inertiaZ;
coefficientTerm0099=coefficientTerm0090/inertiaZ;
coefficientTerm0100=coefficientTerm0091*inertiaX;
coefficientTerm0101=coefficientTerm0092*inertiaX;
coefficientTerm0102=coefficientTerm0093*inertiaX;
coefficientTerm0103=coefficientTerm0094*inertiaY;
coefficientTerm0104=coefficientTerm0095*inertiaY;
coefficientTerm0105=coefficientTerm0096*inertiaY;
coefficientTerm0106=coefficientTerm0097*inertiaZ;
coefficientTerm0107=coefficientTerm0098*inertiaZ;
coefficientTerm0108=coefficientTerm0099*inertiaZ;
coefficientTerm0109=coefficientTerm0106*omegaY;
coefficientTerm0110=coefficientTerm0107*omegaY;
coefficientTerm0111=coefficientTerm0108*omegaY;
coefficientTerm0112=coefficientTerm0103*omegaZ;
coefficientTerm0113=coefficientTerm0104*omegaZ;
coefficientTerm0114=coefficientTerm0105*omegaZ;
coefficientTerm0115=coefficientTerm0112*(-1);
coefficientTerm0116=coefficientTerm0113*(-1);
coefficientTerm0117=coefficientTerm0114*(-1);
coefficientTerm0118=coefficientTerm0111+coefficientTerm0115;
coefficientTerm0119=coefficientTerm0110+coefficientTerm0116;
coefficientTerm0120=coefficientTerm0100*omegaZ;
coefficientTerm0121=coefficientTerm0101*omegaZ;
coefficientTerm0122=coefficientTerm0102*omegaZ;
coefficientTerm0123=coefficientTerm0106*omegaX;
coefficientTerm0124=coefficientTerm0107*omegaX;
coefficientTerm0125=coefficientTerm0108*omegaX;
coefficientTerm0126=coefficientTerm0123*(-1);
coefficientTerm0127=coefficientTerm0124*(-1);
coefficientTerm0128=coefficientTerm0125*(-1);
coefficientTerm0129=coefficientTerm0122+coefficientTerm0126;
coefficientTerm0130=coefficientTerm0121+coefficientTerm0127;
coefficientTerm0142=coefficientTerm0021*coefficientTerm0029;
coefficientTerm0143=coefficientTerm0021*coefficientTerm0030;
coefficientTerm0144=coefficientTerm0022*coefficientTerm0029;
coefficientTerm0145=coefficientTerm0022*coefficientTerm0030;
coefficientTerm0146=coefficientTerm0023*coefficientTerm0027;
coefficientTerm0147=coefficientTerm0023*coefficientTerm0028;
coefficientTerm0148=coefficientTerm0024*coefficientTerm0027;
coefficientTerm0149=coefficientTerm0024*coefficientTerm0028;
coefficientTerm0150=coefficientTerm0146*(-1);
coefficientTerm0151=coefficientTerm0147*(-1);
coefficientTerm0152=coefficientTerm0148*(-1);
coefficientTerm0153=coefficientTerm0149*(-1);
coefficientTerm0154=coefficientTerm0142+coefficientTerm0150;
coefficientTerm0155=coefficientTerm0144+coefficientTerm0151;
coefficientTerm0156=coefficientTerm0143+coefficientTerm0152;
coefficientTerm0157=coefficientTerm0145+coefficientTerm0153;
coefficientTerm0158=coefficientTerm0023*coefficientTerm0025;
coefficientTerm0159=coefficientTerm0023*coefficientTerm0026;
coefficientTerm0160=coefficientTerm0024*coefficientTerm0025;
coefficientTerm0161=coefficientTerm0024*coefficientTerm0026;
coefficientTerm0162=coefficientTerm0019*coefficientTerm0029;
coefficientTerm0163=coefficientTerm0019*coefficientTerm0030;
coefficientTerm0164=coefficientTerm0020*coefficientTerm0029;
coefficientTerm0165=coefficientTerm0020*coefficientTerm0030;
coefficientTerm0166=coefficientTerm0162*(-1);
coefficientTerm0167=coefficientTerm0163*(-1);
coefficientTerm0168=coefficientTerm0164*(-1);
coefficientTerm0169=coefficientTerm0165*(-1);
coefficientTerm0170=coefficientTerm0158+coefficientTerm0166;
coefficientTerm0171=coefficientTerm0160+coefficientTerm0167;
coefficientTerm0172=coefficientTerm0159+coefficientTerm0168;
coefficientTerm0173=coefficientTerm0161+coefficientTerm0169;
coefficientTerm0190=coefficientTerm0154*2;
coefficientTerm0191=coefficientTerm0156*2;
coefficientTerm0192=coefficientTerm0155*2;
coefficientTerm0193=coefficientTerm0157*2;
coefficientTerm0194=coefficientTerm0170*2;
coefficientTerm0195=coefficientTerm0172*2;
coefficientTerm0196=coefficientTerm0171*2;
coefficientTerm0197=coefficientTerm0173*2;
coefficientTerm0202=coefficientTerm0109+coefficientTerm0191;
coefficientTerm0203=coefficientTerm0117+coefficientTerm0192;
coefficientTerm0204=coefficientTerm0119+coefficientTerm0193;
coefficientTerm0205=coefficientTerm0120+coefficientTerm0195;
coefficientTerm0206=coefficientTerm0128+coefficientTerm0196;
coefficientTerm0207=coefficientTerm0130+coefficientTerm0197;
coefficientTerm0211=coefficientTerm0003*coefficientTerm0094;
coefficientTerm0212=coefficientTerm0003*coefficientTerm0095;
coefficientTerm0213=coefficientTerm0003*coefficientTerm0096;
coefficientTerm0214=coefficientTerm0002*coefficientTerm0097;
coefficientTerm0215=coefficientTerm0002*coefficientTerm0098;
coefficientTerm0216=coefficientTerm0002*coefficientTerm0099;
coefficientTerm0217=coefficientTerm0214*(-1);
coefficientTerm0218=coefficientTerm0215*(-1);
coefficientTerm0219=coefficientTerm0216*(-1);
coefficientTerm0220=coefficientTerm0212+coefficientTerm0218;
coefficientTerm0221=coefficientTerm0211+coefficientTerm0219;
coefficientTerm0222=coefficientTerm0001*coefficientTerm0097;
coefficientTerm0223=coefficientTerm0001*coefficientTerm0098;
coefficientTerm0224=coefficientTerm0001*coefficientTerm0099;
coefficientTerm0225=coefficientTerm0003*coefficientTerm0091;
coefficientTerm0226=coefficientTerm0003*coefficientTerm0092;
coefficientTerm0227=coefficientTerm0003*coefficientTerm0093;
coefficientTerm0228=coefficientTerm0225*(-1);
coefficientTerm0229=coefficientTerm0226*(-1);
coefficientTerm0230=coefficientTerm0227*(-1);
coefficientTerm0231=coefficientTerm0223+coefficientTerm0229;
coefficientTerm0232=coefficientTerm0222+coefficientTerm0230;
coefficientTerm0244=coefficientTerm0118+coefficientTerm0221;
coefficientTerm0245=coefficientTerm0204+coefficientTerm0220;
coefficientTerm0246=coefficientTerm0203+coefficientTerm0213;
coefficientTerm0247=coefficientTerm0202+coefficientTerm0217;
coefficientTerm0248=coefficientTerm0129+coefficientTerm0232;
coefficientTerm0249=coefficientTerm0207+coefficientTerm0231;
coefficientTerm0250=coefficientTerm0206+coefficientTerm0224;
coefficientTerm0251=coefficientTerm0205+coefficientTerm0228;
coefficientTerm0256=coefficientTerm0247*(-1);
coefficientTerm0257=coefficientTerm0245*(-1);
coefficientTerm0258=coefficientTerm0244*(-1);
coefficientTerm0259=coefficientTerm0246*(-1);
coefficientTerm0260=coefficientTerm0190*(-1);
coefficientTerm0261=coefficientTerm0251*(-1);
coefficientTerm0262=coefficientTerm0249*(-1);
coefficientTerm0263=coefficientTerm0248*(-1);
coefficientTerm0264=coefficientTerm0250*(-1);
coefficientTerm0265=coefficientTerm0194*(-1);
coefficientTerm0271=coefficientTerm0256/inertiaX;
coefficientTerm0272=coefficientTerm0257/inertiaX;
coefficientTerm0273=coefficientTerm0258/inertiaX;
coefficientTerm0274=coefficientTerm0259/inertiaX;
coefficientTerm0275=coefficientTerm0260/inertiaX;
coefficientTerm0276=coefficientTerm0261/inertiaY;
coefficientTerm0277=coefficientTerm0262/inertiaY;
coefficientTerm0278=coefficientTerm0263/inertiaY;
coefficientTerm0279=coefficientTerm0264/inertiaY;
coefficientTerm0280=coefficientTerm0265/inertiaY;
coefficientTerm0286=omegaZ*(-1);
coefficientTerm0287=omegaX*(-1);
coefficientTerm0288=omegaY*(-1);
coefficientTerm0289=omegaZ*rotation12;
coefficientTerm0290=coefficientTerm0288*rotation13;
coefficientTerm0291=coefficientTerm0289+coefficientTerm0290;
coefficientTerm0292=coefficientTerm0286*rotation11;
coefficientTerm0293=omegaX*rotation13;
coefficientTerm0294=coefficientTerm0292+coefficientTerm0293;
coefficientTerm0295=omegaY*rotation11;
coefficientTerm0296=coefficientTerm0287*rotation12;
coefficientTerm0297=coefficientTerm0295+coefficientTerm0296;
coefficientTerm0298=omegaZ*rotation22;
coefficientTerm0299=coefficientTerm0288*rotation23;
end

function [coefficientTerm0300,coefficientTerm0303,coefficientTerm0306,coefficientTerm0309,coefficientTerm0312,coefficientTerm0315, ...
    coefficientTerm0318,coefficientTerm0319,coefficientTerm0322,coefficientTerm0324,coefficientTerm0327,coefficientTerm0329, ...
    coefficientTerm0332,coefficientTerm0334,coefficientTerm0337,coefficientTerm0339,coefficientTerm0342,coefficientTerm0344, ...
    coefficientTerm0347,coefficientTerm0349,coefficientTerm0352,coefficientTerm0354,coefficientTerm0357,coefficientTerm0359, ...
    coefficientTerm0362,coefficientTerm0364,coefficientTerm0394,coefficientTerm0395,coefficientTerm0396,coefficientTerm0397, ...
    coefficientTerm0398,coefficientTerm0399,coefficientTerm0400,coefficientTerm0401,coefficientTerm0402,coefficientTerm0406, ...
    coefficientTerm0407,coefficientTerm0408,coefficientTerm0412,coefficientTerm0417,coefficientTerm0418,coefficientTerm0419, ...
    coefficientTerm0422,coefficientTerm0423,coefficientTerm0426,coefficientTerm0427,coefficientTerm0428,coefficientTerm0433, ...
    coefficientTerm0434,coefficientTerm0435,coefficientTerm0436,coefficientTerm0441,coefficientTerm0442,coefficientTerm0443, ...
    coefficientTerm0446,coefficientTerm0447,coefficientTerm0450,coefficientTerm0451,coefficientTerm0452,coefficientTerm0457, ...
    coefficientTerm0458,coefficientTerm0459,coefficientTerm0460,coefficientTerm0465,coefficientTerm0466,coefficientTerm0467, ...
    coefficientTerm0470,coefficientTerm0471,coefficientTerm0474,coefficientTerm0475,coefficientTerm0476,coefficientTerm0481, ...
    coefficientTerm0482,coefficientTerm0483,coefficientTerm0501,coefficientTerm0504,coefficientTerm0506,coefficientTerm0508, ...
    coefficientTerm0509,coefficientTerm0511,coefficientTerm0513,coefficientTerm0514,coefficientTerm0516,coefficientTerm0518, ...
    coefficientTerm0519,coefficientTerm0521,coefficientTerm0523,coefficientTerm0524,coefficientTerm0526,coefficientTerm0528, ...
    coefficientTerm0529,coefficientTerm0530,coefficientTerm0531,coefficientTerm0532,coefficientTerm0533,coefficientTerm0534, ...
    coefficientTerm0535,coefficientTerm0536,coefficientTerm0537,coefficientTerm0538,coefficientTerm0539]=dagBlock02(coefficientTerm0298,coefficientTerm0299,coefficientTerm0286,rotation21,omegaX,rotation23, ...
    omegaY,coefficientTerm0287,rotation22,omegaZ,rotation32,coefficientTerm0288, ...
    rotation33,rotation31,coefficientTerm0023,coefficientTerm0024,coefficientTerm0019,coefficientTerm0020, ...
    coefficientTerm0021,coefficientTerm0022,rotation12,rotation13,rotation11,coefficientTerm0294, ...
    coefficientTerm0297,coefficientTerm0291,coefficientTerm0097,coefficientTerm0098,coefficientTerm0099,coefficientTerm0091, ...
    coefficientTerm0092,coefficientTerm0093,coefficientTerm0094,coefficientTerm0095,coefficientTerm0096)
coefficientTerm0300=coefficientTerm0298+coefficientTerm0299;
coefficientTerm0301=coefficientTerm0286*rotation21;
coefficientTerm0302=omegaX*rotation23;
coefficientTerm0303=coefficientTerm0301+coefficientTerm0302;
coefficientTerm0304=omegaY*rotation21;
coefficientTerm0305=coefficientTerm0287*rotation22;
coefficientTerm0306=coefficientTerm0304+coefficientTerm0305;
coefficientTerm0307=omegaZ*rotation32;
coefficientTerm0308=coefficientTerm0288*rotation33;
coefficientTerm0309=coefficientTerm0307+coefficientTerm0308;
coefficientTerm0310=coefficientTerm0286*rotation31;
coefficientTerm0311=omegaX*rotation33;
coefficientTerm0312=coefficientTerm0310+coefficientTerm0311;
coefficientTerm0313=omegaY*rotation31;
coefficientTerm0314=coefficientTerm0287*rotation32;
coefficientTerm0315=coefficientTerm0313+coefficientTerm0314;
coefficientTerm0316=coefficientTerm0023*(-1);
coefficientTerm0317=coefficientTerm0024*(-1);
coefficientTerm0318=coefficientTerm0019*(-1);
coefficientTerm0319=coefficientTerm0020*(-1);
coefficientTerm0320=coefficientTerm0021*(-1);
coefficientTerm0321=coefficientTerm0022*(-1);
coefficientTerm0322=coefficientTerm0023*rotation12;
coefficientTerm0323=coefficientTerm0024*rotation12;
coefficientTerm0324=coefficientTerm0320*rotation13;
coefficientTerm0325=coefficientTerm0321*rotation13;
coefficientTerm0326=coefficientTerm0323+coefficientTerm0325;
coefficientTerm0327=coefficientTerm0316*rotation11;
coefficientTerm0328=coefficientTerm0317*rotation11;
coefficientTerm0329=coefficientTerm0019*rotation13;
coefficientTerm0330=coefficientTerm0020*rotation13;
coefficientTerm0331=coefficientTerm0328+coefficientTerm0330;
coefficientTerm0332=coefficientTerm0021*rotation11;
coefficientTerm0333=coefficientTerm0022*rotation11;
coefficientTerm0334=coefficientTerm0318*rotation12;
coefficientTerm0335=coefficientTerm0319*rotation12;
coefficientTerm0336=coefficientTerm0333+coefficientTerm0335;
coefficientTerm0337=coefficientTerm0023*rotation22;
coefficientTerm0338=coefficientTerm0024*rotation22;
coefficientTerm0339=coefficientTerm0320*rotation23;
coefficientTerm0340=coefficientTerm0321*rotation23;
coefficientTerm0341=coefficientTerm0338+coefficientTerm0340;
coefficientTerm0342=coefficientTerm0316*rotation21;
coefficientTerm0343=coefficientTerm0317*rotation21;
coefficientTerm0344=coefficientTerm0019*rotation23;
coefficientTerm0345=coefficientTerm0020*rotation23;
coefficientTerm0346=coefficientTerm0343+coefficientTerm0345;
coefficientTerm0347=coefficientTerm0021*rotation21;
coefficientTerm0348=coefficientTerm0022*rotation21;
coefficientTerm0349=coefficientTerm0318*rotation22;
coefficientTerm0350=coefficientTerm0319*rotation22;
coefficientTerm0351=coefficientTerm0348+coefficientTerm0350;
coefficientTerm0352=coefficientTerm0023*rotation32;
coefficientTerm0353=coefficientTerm0024*rotation32;
coefficientTerm0354=coefficientTerm0320*rotation33;
coefficientTerm0355=coefficientTerm0321*rotation33;
coefficientTerm0356=coefficientTerm0353+coefficientTerm0355;
coefficientTerm0357=coefficientTerm0316*rotation31;
coefficientTerm0358=coefficientTerm0317*rotation31;
coefficientTerm0359=coefficientTerm0019*rotation33;
coefficientTerm0360=coefficientTerm0020*rotation33;
coefficientTerm0361=coefficientTerm0358+coefficientTerm0360;
coefficientTerm0362=coefficientTerm0021*rotation31;
coefficientTerm0363=coefficientTerm0022*rotation31;
coefficientTerm0364=coefficientTerm0318*rotation32;
coefficientTerm0365=coefficientTerm0319*rotation32;
coefficientTerm0366=coefficientTerm0363+coefficientTerm0365;
coefficientTerm0367=coefficientTerm0294*omegaZ;
coefficientTerm0368=coefficientTerm0288*coefficientTerm0297;
coefficientTerm0369=coefficientTerm0367+coefficientTerm0368;
coefficientTerm0370=coefficientTerm0286*coefficientTerm0291;
coefficientTerm0371=coefficientTerm0297*omegaX;
coefficientTerm0372=coefficientTerm0370+coefficientTerm0371;
coefficientTerm0373=coefficientTerm0291*omegaY;
coefficientTerm0374=coefficientTerm0287*coefficientTerm0294;
coefficientTerm0375=coefficientTerm0373+coefficientTerm0374;
coefficientTerm0376=coefficientTerm0303*omegaZ;
coefficientTerm0377=coefficientTerm0288*coefficientTerm0306;
coefficientTerm0378=coefficientTerm0376+coefficientTerm0377;
coefficientTerm0379=coefficientTerm0286*coefficientTerm0300;
coefficientTerm0380=coefficientTerm0306*omegaX;
coefficientTerm0381=coefficientTerm0379+coefficientTerm0380;
coefficientTerm0382=coefficientTerm0300*omegaY;
coefficientTerm0383=coefficientTerm0287*coefficientTerm0303;
coefficientTerm0384=coefficientTerm0382+coefficientTerm0383;
coefficientTerm0385=coefficientTerm0312*omegaZ;
coefficientTerm0386=coefficientTerm0288*coefficientTerm0315;
coefficientTerm0387=coefficientTerm0385+coefficientTerm0386;
coefficientTerm0388=coefficientTerm0286*coefficientTerm0309;
coefficientTerm0389=coefficientTerm0315*omegaX;
coefficientTerm0390=coefficientTerm0388+coefficientTerm0389;
coefficientTerm0391=coefficientTerm0309*omegaY;
coefficientTerm0392=coefficientTerm0287*coefficientTerm0312;
coefficientTerm0393=coefficientTerm0391+coefficientTerm0392;
coefficientTerm0394=coefficientTerm0326+coefficientTerm0369;
coefficientTerm0395=coefficientTerm0331+coefficientTerm0372;
coefficientTerm0396=coefficientTerm0336+coefficientTerm0375;
coefficientTerm0397=coefficientTerm0341+coefficientTerm0378;
coefficientTerm0398=coefficientTerm0346+coefficientTerm0381;
coefficientTerm0399=coefficientTerm0351+coefficientTerm0384;
coefficientTerm0400=coefficientTerm0356+coefficientTerm0387;
coefficientTerm0401=coefficientTerm0361+coefficientTerm0390;
coefficientTerm0402=coefficientTerm0366+coefficientTerm0393;
coefficientTerm0403=coefficientTerm0097*(-1);
coefficientTerm0404=coefficientTerm0098*(-1);
coefficientTerm0405=coefficientTerm0099*(-1);
coefficientTerm0406=coefficientTerm0091*(-1);
coefficientTerm0407=coefficientTerm0092*(-1);
coefficientTerm0408=coefficientTerm0093*(-1);
coefficientTerm0409=coefficientTerm0094*(-1);
coefficientTerm0410=coefficientTerm0095*(-1);
coefficientTerm0411=coefficientTerm0096*(-1);
coefficientTerm0412=coefficientTerm0097*rotation12;
coefficientTerm0413=coefficientTerm0098*rotation12;
coefficientTerm0414=coefficientTerm0099*rotation12;
coefficientTerm0415=coefficientTerm0409*rotation13;
coefficientTerm0416=coefficientTerm0410*rotation13;
coefficientTerm0417=coefficientTerm0411*rotation13;
coefficientTerm0418=coefficientTerm0414+coefficientTerm0415;
coefficientTerm0419=coefficientTerm0413+coefficientTerm0416;
coefficientTerm0420=coefficientTerm0403*rotation11;
coefficientTerm0421=coefficientTerm0404*rotation11;
coefficientTerm0422=coefficientTerm0405*rotation11;
coefficientTerm0423=coefficientTerm0091*rotation13;
coefficientTerm0424=coefficientTerm0092*rotation13;
coefficientTerm0425=coefficientTerm0093*rotation13;
coefficientTerm0426=coefficientTerm0421+coefficientTerm0424;
coefficientTerm0427=coefficientTerm0420+coefficientTerm0425;
coefficientTerm0428=coefficientTerm0094*rotation11;
coefficientTerm0429=coefficientTerm0095*rotation11;
coefficientTerm0430=coefficientTerm0096*rotation11;
coefficientTerm0431=coefficientTerm0406*rotation12;
coefficientTerm0432=coefficientTerm0407*rotation12;
coefficientTerm0433=coefficientTerm0408*rotation12;
coefficientTerm0434=coefficientTerm0430+coefficientTerm0431;
coefficientTerm0435=coefficientTerm0429+coefficientTerm0432;
coefficientTerm0436=coefficientTerm0097*rotation22;
coefficientTerm0437=coefficientTerm0098*rotation22;
coefficientTerm0438=coefficientTerm0099*rotation22;
coefficientTerm0439=coefficientTerm0409*rotation23;
coefficientTerm0440=coefficientTerm0410*rotation23;
coefficientTerm0441=coefficientTerm0411*rotation23;
coefficientTerm0442=coefficientTerm0438+coefficientTerm0439;
coefficientTerm0443=coefficientTerm0437+coefficientTerm0440;
coefficientTerm0444=coefficientTerm0403*rotation21;
coefficientTerm0445=coefficientTerm0404*rotation21;
coefficientTerm0446=coefficientTerm0405*rotation21;
coefficientTerm0447=coefficientTerm0091*rotation23;
coefficientTerm0448=coefficientTerm0092*rotation23;
coefficientTerm0449=coefficientTerm0093*rotation23;
coefficientTerm0450=coefficientTerm0445+coefficientTerm0448;
coefficientTerm0451=coefficientTerm0444+coefficientTerm0449;
coefficientTerm0452=coefficientTerm0094*rotation21;
coefficientTerm0453=coefficientTerm0095*rotation21;
coefficientTerm0454=coefficientTerm0096*rotation21;
coefficientTerm0455=coefficientTerm0406*rotation22;
coefficientTerm0456=coefficientTerm0407*rotation22;
coefficientTerm0457=coefficientTerm0408*rotation22;
coefficientTerm0458=coefficientTerm0454+coefficientTerm0455;
coefficientTerm0459=coefficientTerm0453+coefficientTerm0456;
coefficientTerm0460=coefficientTerm0097*rotation32;
coefficientTerm0461=coefficientTerm0098*rotation32;
coefficientTerm0462=coefficientTerm0099*rotation32;
coefficientTerm0463=coefficientTerm0409*rotation33;
coefficientTerm0464=coefficientTerm0410*rotation33;
coefficientTerm0465=coefficientTerm0411*rotation33;
coefficientTerm0466=coefficientTerm0462+coefficientTerm0463;
coefficientTerm0467=coefficientTerm0461+coefficientTerm0464;
coefficientTerm0468=coefficientTerm0403*rotation31;
coefficientTerm0469=coefficientTerm0404*rotation31;
coefficientTerm0470=coefficientTerm0405*rotation31;
coefficientTerm0471=coefficientTerm0091*rotation33;
coefficientTerm0472=coefficientTerm0092*rotation33;
coefficientTerm0473=coefficientTerm0093*rotation33;
coefficientTerm0474=coefficientTerm0469+coefficientTerm0472;
coefficientTerm0475=coefficientTerm0468+coefficientTerm0473;
coefficientTerm0476=coefficientTerm0094*rotation31;
coefficientTerm0477=coefficientTerm0095*rotation31;
coefficientTerm0478=coefficientTerm0096*rotation31;
coefficientTerm0479=coefficientTerm0406*rotation32;
coefficientTerm0480=coefficientTerm0407*rotation32;
coefficientTerm0481=coefficientTerm0408*rotation32;
coefficientTerm0482=coefficientTerm0478+coefficientTerm0479;
coefficientTerm0483=coefficientTerm0477+coefficientTerm0480;
coefficientTerm0484=coefficientTerm0023*coefficientTerm0294;
coefficientTerm0485=coefficientTerm0024*coefficientTerm0294;
coefficientTerm0486=coefficientTerm0297*coefficientTerm0320;
coefficientTerm0487=coefficientTerm0297*coefficientTerm0321;
coefficientTerm0488=coefficientTerm0485+coefficientTerm0487;
coefficientTerm0489=coefficientTerm0291*coefficientTerm0316;
coefficientTerm0490=coefficientTerm0291*coefficientTerm0317;
coefficientTerm0491=coefficientTerm0019*coefficientTerm0297;
coefficientTerm0492=coefficientTerm0020*coefficientTerm0297;
coefficientTerm0493=coefficientTerm0490+coefficientTerm0492;
coefficientTerm0494=coefficientTerm0021*coefficientTerm0291;
coefficientTerm0495=coefficientTerm0022*coefficientTerm0291;
coefficientTerm0496=coefficientTerm0294*coefficientTerm0318;
coefficientTerm0497=coefficientTerm0294*coefficientTerm0319;
coefficientTerm0498=coefficientTerm0495+coefficientTerm0497;
coefficientTerm0499=coefficientTerm0023*coefficientTerm0303;
coefficientTerm0500=coefficientTerm0024*coefficientTerm0303;
coefficientTerm0501=coefficientTerm0306*coefficientTerm0320;
coefficientTerm0502=coefficientTerm0306*coefficientTerm0321;
coefficientTerm0503=coefficientTerm0500+coefficientTerm0502;
coefficientTerm0504=coefficientTerm0300*coefficientTerm0316;
coefficientTerm0505=coefficientTerm0300*coefficientTerm0317;
coefficientTerm0506=coefficientTerm0019*coefficientTerm0306;
coefficientTerm0507=coefficientTerm0020*coefficientTerm0306;
coefficientTerm0508=coefficientTerm0505+coefficientTerm0507;
coefficientTerm0509=coefficientTerm0021*coefficientTerm0300;
coefficientTerm0510=coefficientTerm0022*coefficientTerm0300;
coefficientTerm0511=coefficientTerm0303*coefficientTerm0318;
coefficientTerm0512=coefficientTerm0303*coefficientTerm0319;
coefficientTerm0513=coefficientTerm0510+coefficientTerm0512;
coefficientTerm0514=coefficientTerm0023*coefficientTerm0312;
coefficientTerm0515=coefficientTerm0024*coefficientTerm0312;
coefficientTerm0516=coefficientTerm0315*coefficientTerm0320;
coefficientTerm0517=coefficientTerm0315*coefficientTerm0321;
coefficientTerm0518=coefficientTerm0515+coefficientTerm0517;
coefficientTerm0519=coefficientTerm0309*coefficientTerm0316;
coefficientTerm0520=coefficientTerm0309*coefficientTerm0317;
coefficientTerm0521=coefficientTerm0019*coefficientTerm0315;
coefficientTerm0522=coefficientTerm0020*coefficientTerm0315;
coefficientTerm0523=coefficientTerm0520+coefficientTerm0522;
coefficientTerm0524=coefficientTerm0021*coefficientTerm0309;
coefficientTerm0525=coefficientTerm0022*coefficientTerm0309;
coefficientTerm0526=coefficientTerm0312*coefficientTerm0318;
coefficientTerm0527=coefficientTerm0312*coefficientTerm0319;
coefficientTerm0528=coefficientTerm0525+coefficientTerm0527;
coefficientTerm0529=coefficientTerm0484*2;
coefficientTerm0530=coefficientTerm0488*2;
coefficientTerm0531=coefficientTerm0486*2;
coefficientTerm0532=coefficientTerm0489*2;
coefficientTerm0533=coefficientTerm0493*2;
coefficientTerm0534=coefficientTerm0491*2;
coefficientTerm0535=coefficientTerm0494*2;
coefficientTerm0536=coefficientTerm0498*2;
coefficientTerm0537=coefficientTerm0496*2;
coefficientTerm0538=coefficientTerm0499*2;
coefficientTerm0539=coefficientTerm0503*2;
end

function [coefficientTerm0655,coefficientTerm0656,coefficientTerm0657,coefficientTerm0658,coefficientTerm0659,coefficientTerm0660, ...
    coefficientTerm0661,coefficientTerm0662,coefficientTerm0663,coefficientTerm0664,coefficientTerm0665,coefficientTerm0666, ...
    coefficientTerm0667,coefficientTerm0668,coefficientTerm0669,coefficientTerm0670,coefficientTerm0671,coefficientTerm0672, ...
    coefficientTerm0673,coefficientTerm0674,coefficientTerm0675,coefficientTerm0676,coefficientTerm0677,coefficientTerm0678, ...
    coefficientTerm0679,coefficientTerm0680,coefficientTerm0681,coefficientTerm0682,coefficientTerm0683,coefficientTerm0684, ...
    coefficientTerm0685,coefficientTerm0686,coefficientTerm0687,coefficientTerm0688,coefficientTerm0689,coefficientTerm0690, ...
    coefficientTerm0738,coefficientTerm0743,coefficientTerm0780,coefficientTerm0785,coefficientTerm0786,coefficientTerm0789, ...
    coefficientTerm0822,coefficientTerm0827,coefficientTerm0828,coefficientTerm0829,coefficientTerm0830,coefficientTerm0831, ...
    coefficientTerm0926,coefficientTerm0927,coefficientTerm0936,coefficientTerm0937,coefficientTerm0938,coefficientTerm0939, ...
    coefficientTerm0948,coefficientTerm0949,coefficientTerm0950,coefficientTerm0951,coefficientTerm0960,coefficientTerm0961]=dagBlock03(coefficientTerm0501,coefficientTerm0504,coefficientTerm0508,coefficientTerm0506,coefficientTerm0509,coefficientTerm0513, ...
    coefficientTerm0511,coefficientTerm0514,coefficientTerm0518,coefficientTerm0516,coefficientTerm0519,coefficientTerm0523, ...
    coefficientTerm0521,coefficientTerm0524,coefficientTerm0528,coefficientTerm0526,coefficientTerm0417,coefficientTerm0529, ...
    coefficientTerm0419,coefficientTerm0530,coefficientTerm0412,coefficientTerm0531,coefficientTerm0423,coefficientTerm0532, ...
    coefficientTerm0426,coefficientTerm0533,coefficientTerm0422,coefficientTerm0534,coefficientTerm0433,coefficientTerm0535, ...
    coefficientTerm0435,coefficientTerm0536,coefficientTerm0428,coefficientTerm0537,coefficientTerm0441,coefficientTerm0538, ...
    coefficientTerm0443,coefficientTerm0539,coefficientTerm0436,coefficientTerm0447,coefficientTerm0450,coefficientTerm0446, ...
    coefficientTerm0457,coefficientTerm0459,coefficientTerm0452,coefficientTerm0465,coefficientTerm0467,coefficientTerm0460, ...
    coefficientTerm0471,coefficientTerm0474,coefficientTerm0470,coefficientTerm0481,coefficientTerm0483,coefficientTerm0476, ...
    coefficientTerm0327,omegaZ,coefficientTerm0395,coefficientTerm0329,coefficientTerm0288,coefficientTerm0332, ...
    coefficientTerm0396,coefficientTerm0334,coefficientTerm0286,coefficientTerm0322,coefficientTerm0394,coefficientTerm0324, ...
    omegaX,omegaY,coefficientTerm0287,coefficientTerm0342,coefficientTerm0398,coefficientTerm0344, ...
    coefficientTerm0347,coefficientTerm0399,coefficientTerm0349,coefficientTerm0337,coefficientTerm0397,coefficientTerm0339, ...
    coefficientTerm0357,coefficientTerm0401,coefficientTerm0359,coefficientTerm0362,coefficientTerm0402,coefficientTerm0364, ...
    coefficientTerm0352,coefficientTerm0400,coefficientTerm0354,coefficientTerm0418,coefficientTerm0427,coefficientTerm0434, ...
    coefficientTerm0442,coefficientTerm0451,coefficientTerm0458,coefficientTerm0466,coefficientTerm0475,coefficientTerm0482, ...
    coefficientTerm0271,coefficientTerm0272,coefficientTerm0273,coefficientTerm0274,coefficientTerm0275,coefficientTerm0276, ...
    rotation11,coefficientTerm0277,coefficientTerm0278,coefficientTerm0279,coefficientTerm0280,rotation12, ...
    rotation21,rotation22,rotation31,rotation32,coefficientTerm0094,coefficientTerm0291, ...
    coefficientTerm0095,coefficientTerm0096,coefficientTerm0294,coefficientTerm0406,coefficientTerm0407,coefficientTerm0408, ...
    coefficientTerm0300,coefficientTerm0303,coefficientTerm0309,coefficientTerm0312)
coefficientTerm0540=coefficientTerm0501*2;
coefficientTerm0541=coefficientTerm0504*2;
coefficientTerm0542=coefficientTerm0508*2;
coefficientTerm0543=coefficientTerm0506*2;
coefficientTerm0544=coefficientTerm0509*2;
coefficientTerm0545=coefficientTerm0513*2;
coefficientTerm0546=coefficientTerm0511*2;
coefficientTerm0547=coefficientTerm0514*2;
coefficientTerm0548=coefficientTerm0518*2;
coefficientTerm0549=coefficientTerm0516*2;
coefficientTerm0550=coefficientTerm0519*2;
coefficientTerm0551=coefficientTerm0523*2;
coefficientTerm0552=coefficientTerm0521*2;
coefficientTerm0553=coefficientTerm0524*2;
coefficientTerm0554=coefficientTerm0528*2;
coefficientTerm0555=coefficientTerm0526*2;
coefficientTerm0556=coefficientTerm0417+coefficientTerm0529;
coefficientTerm0557=coefficientTerm0419+coefficientTerm0530;
coefficientTerm0558=coefficientTerm0412+coefficientTerm0531;
coefficientTerm0559=coefficientTerm0423+coefficientTerm0532;
coefficientTerm0560=coefficientTerm0426+coefficientTerm0533;
coefficientTerm0561=coefficientTerm0422+coefficientTerm0534;
coefficientTerm0562=coefficientTerm0433+coefficientTerm0535;
coefficientTerm0563=coefficientTerm0435+coefficientTerm0536;
coefficientTerm0564=coefficientTerm0428+coefficientTerm0537;
coefficientTerm0565=coefficientTerm0441+coefficientTerm0538;
coefficientTerm0566=coefficientTerm0443+coefficientTerm0539;
coefficientTerm0567=coefficientTerm0436+coefficientTerm0540;
coefficientTerm0568=coefficientTerm0447+coefficientTerm0541;
coefficientTerm0569=coefficientTerm0450+coefficientTerm0542;
coefficientTerm0570=coefficientTerm0446+coefficientTerm0543;
coefficientTerm0571=coefficientTerm0457+coefficientTerm0544;
coefficientTerm0572=coefficientTerm0459+coefficientTerm0545;
coefficientTerm0573=coefficientTerm0452+coefficientTerm0546;
coefficientTerm0574=coefficientTerm0465+coefficientTerm0547;
coefficientTerm0575=coefficientTerm0467+coefficientTerm0548;
coefficientTerm0576=coefficientTerm0460+coefficientTerm0549;
coefficientTerm0577=coefficientTerm0471+coefficientTerm0550;
coefficientTerm0578=coefficientTerm0474+coefficientTerm0551;
coefficientTerm0579=coefficientTerm0470+coefficientTerm0552;
coefficientTerm0580=coefficientTerm0481+coefficientTerm0553;
coefficientTerm0581=coefficientTerm0483+coefficientTerm0554;
coefficientTerm0582=coefficientTerm0476+coefficientTerm0555;
coefficientTerm0583=coefficientTerm0327*omegaZ;
coefficientTerm0584=coefficientTerm0395*omegaZ;
coefficientTerm0585=coefficientTerm0329*omegaZ;
coefficientTerm0586=coefficientTerm0288*coefficientTerm0332;
coefficientTerm0587=coefficientTerm0288*coefficientTerm0396;
coefficientTerm0588=coefficientTerm0288*coefficientTerm0334;
coefficientTerm0589=coefficientTerm0584+coefficientTerm0587;
coefficientTerm0590=coefficientTerm0585+coefficientTerm0588;
coefficientTerm0591=coefficientTerm0286*coefficientTerm0322;
coefficientTerm0592=coefficientTerm0286*coefficientTerm0394;
coefficientTerm0593=coefficientTerm0286*coefficientTerm0324;
coefficientTerm0594=coefficientTerm0332*omegaX;
coefficientTerm0595=coefficientTerm0396*omegaX;
coefficientTerm0596=coefficientTerm0334*omegaX;
coefficientTerm0597=coefficientTerm0593+coefficientTerm0594;
coefficientTerm0598=coefficientTerm0592+coefficientTerm0595;
coefficientTerm0599=coefficientTerm0322*omegaY;
coefficientTerm0600=coefficientTerm0394*omegaY;
coefficientTerm0601=coefficientTerm0324*omegaY;
coefficientTerm0602=coefficientTerm0287*coefficientTerm0327;
coefficientTerm0603=coefficientTerm0287*coefficientTerm0395;
coefficientTerm0604=coefficientTerm0287*coefficientTerm0329;
coefficientTerm0605=coefficientTerm0599+coefficientTerm0602;
coefficientTerm0606=coefficientTerm0600+coefficientTerm0603;
coefficientTerm0607=coefficientTerm0342*omegaZ;
coefficientTerm0608=coefficientTerm0398*omegaZ;
coefficientTerm0609=coefficientTerm0344*omegaZ;
coefficientTerm0610=coefficientTerm0288*coefficientTerm0347;
coefficientTerm0611=coefficientTerm0288*coefficientTerm0399;
coefficientTerm0612=coefficientTerm0288*coefficientTerm0349;
coefficientTerm0613=coefficientTerm0608+coefficientTerm0611;
coefficientTerm0614=coefficientTerm0609+coefficientTerm0612;
coefficientTerm0615=coefficientTerm0286*coefficientTerm0337;
coefficientTerm0616=coefficientTerm0286*coefficientTerm0397;
coefficientTerm0617=coefficientTerm0286*coefficientTerm0339;
coefficientTerm0618=coefficientTerm0347*omegaX;
coefficientTerm0619=coefficientTerm0399*omegaX;
coefficientTerm0620=coefficientTerm0349*omegaX;
coefficientTerm0621=coefficientTerm0617+coefficientTerm0618;
coefficientTerm0622=coefficientTerm0616+coefficientTerm0619;
coefficientTerm0623=coefficientTerm0337*omegaY;
coefficientTerm0624=coefficientTerm0397*omegaY;
coefficientTerm0625=coefficientTerm0339*omegaY;
coefficientTerm0626=coefficientTerm0287*coefficientTerm0342;
coefficientTerm0627=coefficientTerm0287*coefficientTerm0398;
coefficientTerm0628=coefficientTerm0287*coefficientTerm0344;
coefficientTerm0629=coefficientTerm0623+coefficientTerm0626;
coefficientTerm0630=coefficientTerm0624+coefficientTerm0627;
coefficientTerm0631=coefficientTerm0357*omegaZ;
coefficientTerm0632=coefficientTerm0401*omegaZ;
coefficientTerm0633=coefficientTerm0359*omegaZ;
coefficientTerm0634=coefficientTerm0288*coefficientTerm0362;
coefficientTerm0635=coefficientTerm0288*coefficientTerm0402;
coefficientTerm0636=coefficientTerm0288*coefficientTerm0364;
coefficientTerm0637=coefficientTerm0632+coefficientTerm0635;
coefficientTerm0638=coefficientTerm0633+coefficientTerm0636;
coefficientTerm0639=coefficientTerm0286*coefficientTerm0352;
coefficientTerm0640=coefficientTerm0286*coefficientTerm0400;
coefficientTerm0641=coefficientTerm0286*coefficientTerm0354;
coefficientTerm0642=coefficientTerm0362*omegaX;
coefficientTerm0643=coefficientTerm0402*omegaX;
coefficientTerm0644=coefficientTerm0364*omegaX;
coefficientTerm0645=coefficientTerm0641+coefficientTerm0642;
coefficientTerm0646=coefficientTerm0640+coefficientTerm0643;
coefficientTerm0647=coefficientTerm0352*omegaY;
coefficientTerm0648=coefficientTerm0400*omegaY;
coefficientTerm0649=coefficientTerm0354*omegaY;
coefficientTerm0650=coefficientTerm0287*coefficientTerm0357;
coefficientTerm0651=coefficientTerm0287*coefficientTerm0401;
coefficientTerm0652=coefficientTerm0287*coefficientTerm0359;
coefficientTerm0653=coefficientTerm0647+coefficientTerm0650;
coefficientTerm0654=coefficientTerm0648+coefficientTerm0651;
coefficientTerm0655=coefficientTerm0556+coefficientTerm0583;
coefficientTerm0656=coefficientTerm0557+coefficientTerm0589;
coefficientTerm0657=coefficientTerm0418+coefficientTerm0590;
coefficientTerm0658=coefficientTerm0558+coefficientTerm0586;
coefficientTerm0659=coefficientTerm0559+coefficientTerm0591;
coefficientTerm0660=coefficientTerm0560+coefficientTerm0598;
coefficientTerm0661=coefficientTerm0427+coefficientTerm0597;
coefficientTerm0662=coefficientTerm0561+coefficientTerm0596;
coefficientTerm0663=coefficientTerm0434+coefficientTerm0605;
coefficientTerm0664=coefficientTerm0563+coefficientTerm0606;
coefficientTerm0665=coefficientTerm0562+coefficientTerm0601;
coefficientTerm0666=coefficientTerm0564+coefficientTerm0604;
coefficientTerm0667=coefficientTerm0565+coefficientTerm0607;
coefficientTerm0668=coefficientTerm0566+coefficientTerm0613;
coefficientTerm0669=coefficientTerm0442+coefficientTerm0614;
coefficientTerm0670=coefficientTerm0567+coefficientTerm0610;
coefficientTerm0671=coefficientTerm0568+coefficientTerm0615;
coefficientTerm0672=coefficientTerm0569+coefficientTerm0622;
coefficientTerm0673=coefficientTerm0451+coefficientTerm0621;
coefficientTerm0674=coefficientTerm0570+coefficientTerm0620;
coefficientTerm0675=coefficientTerm0458+coefficientTerm0629;
coefficientTerm0676=coefficientTerm0572+coefficientTerm0630;
coefficientTerm0677=coefficientTerm0571+coefficientTerm0625;
coefficientTerm0678=coefficientTerm0573+coefficientTerm0628;
coefficientTerm0679=coefficientTerm0574+coefficientTerm0631;
coefficientTerm0680=coefficientTerm0575+coefficientTerm0637;
coefficientTerm0681=coefficientTerm0466+coefficientTerm0638;
coefficientTerm0682=coefficientTerm0576+coefficientTerm0634;
coefficientTerm0683=coefficientTerm0577+coefficientTerm0639;
coefficientTerm0684=coefficientTerm0578+coefficientTerm0646;
coefficientTerm0685=coefficientTerm0475+coefficientTerm0645;
coefficientTerm0686=coefficientTerm0579+coefficientTerm0644;
coefficientTerm0687=coefficientTerm0482+coefficientTerm0653;
coefficientTerm0688=coefficientTerm0581+coefficientTerm0654;
coefficientTerm0689=coefficientTerm0580+coefficientTerm0649;
coefficientTerm0690=coefficientTerm0582+coefficientTerm0652;
coefficientTerm0696=coefficientTerm0271*(-1);
coefficientTerm0697=coefficientTerm0272*(-1);
coefficientTerm0698=coefficientTerm0273*(-1);
coefficientTerm0699=coefficientTerm0274*(-1);
coefficientTerm0700=coefficientTerm0275*(-1);
coefficientTerm0734=coefficientTerm0276*rotation11;
coefficientTerm0735=coefficientTerm0277*rotation11;
coefficientTerm0736=coefficientTerm0278*rotation11;
coefficientTerm0737=coefficientTerm0279*rotation11;
coefficientTerm0738=coefficientTerm0280*rotation11;
coefficientTerm0739=coefficientTerm0696*rotation12;
coefficientTerm0740=coefficientTerm0697*rotation12;
coefficientTerm0741=coefficientTerm0698*rotation12;
coefficientTerm0742=coefficientTerm0699*rotation12;
coefficientTerm0743=coefficientTerm0700*rotation12;
coefficientTerm0744=coefficientTerm0736+coefficientTerm0739;
coefficientTerm0745=coefficientTerm0735+coefficientTerm0740;
coefficientTerm0746=coefficientTerm0737+coefficientTerm0741;
coefficientTerm0747=coefficientTerm0734+coefficientTerm0742;
coefficientTerm0776=coefficientTerm0276*rotation21;
coefficientTerm0777=coefficientTerm0277*rotation21;
coefficientTerm0778=coefficientTerm0278*rotation21;
coefficientTerm0779=coefficientTerm0279*rotation21;
coefficientTerm0780=coefficientTerm0280*rotation21;
coefficientTerm0781=coefficientTerm0696*rotation22;
coefficientTerm0782=coefficientTerm0697*rotation22;
coefficientTerm0783=coefficientTerm0698*rotation22;
coefficientTerm0784=coefficientTerm0699*rotation22;
coefficientTerm0785=coefficientTerm0700*rotation22;
coefficientTerm0786=coefficientTerm0778+coefficientTerm0781;
coefficientTerm0787=coefficientTerm0777+coefficientTerm0782;
coefficientTerm0788=coefficientTerm0779+coefficientTerm0783;
coefficientTerm0789=coefficientTerm0776+coefficientTerm0784;
coefficientTerm0818=coefficientTerm0276*rotation31;
coefficientTerm0819=coefficientTerm0277*rotation31;
coefficientTerm0820=coefficientTerm0278*rotation31;
coefficientTerm0821=coefficientTerm0279*rotation31;
coefficientTerm0822=coefficientTerm0280*rotation31;
coefficientTerm0823=coefficientTerm0696*rotation32;
coefficientTerm0824=coefficientTerm0697*rotation32;
coefficientTerm0825=coefficientTerm0698*rotation32;
coefficientTerm0826=coefficientTerm0699*rotation32;
coefficientTerm0827=coefficientTerm0700*rotation32;
coefficientTerm0828=coefficientTerm0820+coefficientTerm0823;
coefficientTerm0829=coefficientTerm0819+coefficientTerm0824;
coefficientTerm0830=coefficientTerm0821+coefficientTerm0825;
coefficientTerm0831=coefficientTerm0818+coefficientTerm0826;
coefficientTerm0848=coefficientTerm0094*coefficientTerm0291;
coefficientTerm0849=coefficientTerm0095*coefficientTerm0291;
coefficientTerm0850=coefficientTerm0096*coefficientTerm0291;
coefficientTerm0851=coefficientTerm0294*coefficientTerm0406;
coefficientTerm0852=coefficientTerm0294*coefficientTerm0407;
coefficientTerm0853=coefficientTerm0294*coefficientTerm0408;
coefficientTerm0854=coefficientTerm0850+coefficientTerm0851;
coefficientTerm0855=coefficientTerm0849+coefficientTerm0852;
coefficientTerm0872=coefficientTerm0094*coefficientTerm0300;
coefficientTerm0873=coefficientTerm0095*coefficientTerm0300;
coefficientTerm0874=coefficientTerm0096*coefficientTerm0300;
coefficientTerm0875=coefficientTerm0303*coefficientTerm0406;
coefficientTerm0876=coefficientTerm0303*coefficientTerm0407;
coefficientTerm0877=coefficientTerm0303*coefficientTerm0408;
coefficientTerm0878=coefficientTerm0874+coefficientTerm0875;
coefficientTerm0879=coefficientTerm0873+coefficientTerm0876;
coefficientTerm0896=coefficientTerm0094*coefficientTerm0309;
coefficientTerm0897=coefficientTerm0095*coefficientTerm0309;
coefficientTerm0898=coefficientTerm0096*coefficientTerm0309;
coefficientTerm0899=coefficientTerm0312*coefficientTerm0406;
coefficientTerm0900=coefficientTerm0312*coefficientTerm0407;
coefficientTerm0901=coefficientTerm0312*coefficientTerm0408;
coefficientTerm0902=coefficientTerm0898+coefficientTerm0899;
coefficientTerm0903=coefficientTerm0897+coefficientTerm0900;
coefficientTerm0912=coefficientTerm0848*3;
coefficientTerm0913=coefficientTerm0855*3;
coefficientTerm0914=coefficientTerm0854*3;
coefficientTerm0915=coefficientTerm0853*3;
coefficientTerm0924=coefficientTerm0872*3;
coefficientTerm0925=coefficientTerm0879*3;
coefficientTerm0926=coefficientTerm0878*3;
coefficientTerm0927=coefficientTerm0877*3;
coefficientTerm0936=coefficientTerm0896*3;
coefficientTerm0937=coefficientTerm0903*3;
coefficientTerm0938=coefficientTerm0902*3;
coefficientTerm0939=coefficientTerm0901*3;
coefficientTerm0948=coefficientTerm0746+coefficientTerm0912;
coefficientTerm0949=coefficientTerm0745+coefficientTerm0913;
coefficientTerm0950=coefficientTerm0747+coefficientTerm0914;
coefficientTerm0951=coefficientTerm0744+coefficientTerm0915;
coefficientTerm0960=coefficientTerm0788+coefficientTerm0924;
coefficientTerm0961=coefficientTerm0787+coefficientTerm0925;
end

function [coefficientTerm1140,coefficientTerm1143,coefficientTerm1164,coefficientTerm1167,coefficientTerm1188,coefficientTerm1191, ...
    coefficientTerm1204,coefficientTerm1208,coefficientTerm1222,coefficientTerm1226,coefficientTerm1240,coefficientTerm1244, ...
    coefficientTerm1362,coefficientTerm1363,coefficientTerm1364,coefficientTerm1365,coefficientTerm1374,coefficientTerm1375, ...
    coefficientTerm1376,coefficientTerm1377,coefficientTerm1386,coefficientTerm1387,coefficientTerm1388,coefficientTerm1389, ...
    coefficientTerm1393,coefficientTerm1397,coefficientTerm1401,coefficientTerm1414,coefficientTerm1415,coefficientTerm1416, ...
    coefficientTerm1417,coefficientTerm1421,coefficientTerm1425,coefficientTerm1429,coefficientTerm1433,coefficientTerm1437, ...
    coefficientTerm1441,coefficientTerm1469,coefficientTerm1470,coefficientTerm1471,coefficientTerm1478,coefficientTerm1479, ...
    coefficientTerm1480,coefficientTerm1481,coefficientTerm1484,coefficientTerm1485]=dagBlock04(coefficientTerm0789,coefficientTerm0926,coefficientTerm0786,coefficientTerm0927,coefficientTerm0830,coefficientTerm0936, ...
    coefficientTerm0829,coefficientTerm0937,coefficientTerm0831,coefficientTerm0938,coefficientTerm0828,coefficientTerm0939, ...
    coefficientTerm0021,coefficientTerm0322,coefficientTerm0022,coefficientTerm0394,coefficientTerm0324,coefficientTerm0318, ...
    coefficientTerm0327,coefficientTerm0319,coefficientTerm0395,coefficientTerm0329,coefficientTerm0337,coefficientTerm0397, ...
    coefficientTerm0339,coefficientTerm0342,coefficientTerm0398,coefficientTerm0344,coefficientTerm0352,coefficientTerm0400, ...
    coefficientTerm0354,coefficientTerm0357,coefficientTerm0401,coefficientTerm0359,coefficientTerm0743,coefficientTerm0950, ...
    coefficientTerm0951,coefficientTerm0949,coefficientTerm0738,coefficientTerm0948,coefficientTerm0785,coefficientTerm0961, ...
    coefficientTerm0780,coefficientTerm0960,coefficientTerm0827,coefficientTerm0822,coefficientTerm0658,omegaY, ...
    coefficientTerm0656,coefficientTerm0657,coefficientTerm0655,coefficientTerm0287,coefficientTerm0661,coefficientTerm0660, ...
    coefficientTerm0662,coefficientTerm0659,coefficientTerm0670,coefficientTerm0668,coefficientTerm0669,coefficientTerm0667, ...
    coefficientTerm0673,coefficientTerm0672,coefficientTerm0674,coefficientTerm0671,coefficientTerm0682,coefficientTerm0680, ...
    coefficientTerm0681,coefficientTerm0679,coefficientTerm0685,coefficientTerm0684,coefficientTerm0686,coefficientTerm0683, ...
    cableOmegaY,cableZ,cableOmegaZ,cableY,cableX,cableOmegaX, ...
    rotation33,rotation23,rotation13,massLength,coefficientTerm0315,coefficientTerm0306, ...
    coefficientTerm0297)
coefficientTerm0962=coefficientTerm0789+coefficientTerm0926;
coefficientTerm0963=coefficientTerm0786+coefficientTerm0927;
coefficientTerm0972=coefficientTerm0830+coefficientTerm0936;
coefficientTerm0973=coefficientTerm0829+coefficientTerm0937;
coefficientTerm0974=coefficientTerm0831+coefficientTerm0938;
coefficientTerm0975=coefficientTerm0828+coefficientTerm0939;
coefficientTerm1008=coefficientTerm0021*coefficientTerm0322;
coefficientTerm1009=coefficientTerm0022*coefficientTerm0322;
coefficientTerm1010=coefficientTerm0021*coefficientTerm0394;
coefficientTerm1011=coefficientTerm0022*coefficientTerm0394;
coefficientTerm1012=coefficientTerm0021*coefficientTerm0324;
coefficientTerm1013=coefficientTerm0022*coefficientTerm0324;
coefficientTerm1014=coefficientTerm1010+coefficientTerm1013;
coefficientTerm1015=coefficientTerm0318*coefficientTerm0327;
coefficientTerm1016=coefficientTerm0319*coefficientTerm0327;
coefficientTerm1017=coefficientTerm0318*coefficientTerm0395;
coefficientTerm1018=coefficientTerm0319*coefficientTerm0395;
coefficientTerm1019=coefficientTerm0318*coefficientTerm0329;
coefficientTerm1020=coefficientTerm0319*coefficientTerm0329;
coefficientTerm1021=coefficientTerm1017+coefficientTerm1020;
coefficientTerm1022=coefficientTerm1009+coefficientTerm1016;
coefficientTerm1023=coefficientTerm1011+coefficientTerm1018;
coefficientTerm1056=coefficientTerm0021*coefficientTerm0337;
coefficientTerm1057=coefficientTerm0022*coefficientTerm0337;
coefficientTerm1058=coefficientTerm0021*coefficientTerm0397;
coefficientTerm1059=coefficientTerm0022*coefficientTerm0397;
coefficientTerm1060=coefficientTerm0021*coefficientTerm0339;
coefficientTerm1061=coefficientTerm0022*coefficientTerm0339;
coefficientTerm1062=coefficientTerm1058+coefficientTerm1061;
coefficientTerm1063=coefficientTerm0318*coefficientTerm0342;
coefficientTerm1064=coefficientTerm0319*coefficientTerm0342;
coefficientTerm1065=coefficientTerm0318*coefficientTerm0398;
coefficientTerm1066=coefficientTerm0319*coefficientTerm0398;
coefficientTerm1067=coefficientTerm0318*coefficientTerm0344;
coefficientTerm1068=coefficientTerm0319*coefficientTerm0344;
coefficientTerm1069=coefficientTerm1065+coefficientTerm1068;
coefficientTerm1070=coefficientTerm1057+coefficientTerm1064;
coefficientTerm1071=coefficientTerm1059+coefficientTerm1066;
coefficientTerm1104=coefficientTerm0021*coefficientTerm0352;
coefficientTerm1105=coefficientTerm0022*coefficientTerm0352;
coefficientTerm1106=coefficientTerm0021*coefficientTerm0400;
coefficientTerm1107=coefficientTerm0022*coefficientTerm0400;
coefficientTerm1108=coefficientTerm0021*coefficientTerm0354;
coefficientTerm1109=coefficientTerm0022*coefficientTerm0354;
coefficientTerm1110=coefficientTerm1106+coefficientTerm1109;
coefficientTerm1111=coefficientTerm0318*coefficientTerm0357;
coefficientTerm1112=coefficientTerm0319*coefficientTerm0357;
coefficientTerm1113=coefficientTerm0318*coefficientTerm0401;
coefficientTerm1114=coefficientTerm0319*coefficientTerm0401;
coefficientTerm1115=coefficientTerm0318*coefficientTerm0359;
coefficientTerm1116=coefficientTerm0319*coefficientTerm0359;
coefficientTerm1117=coefficientTerm1113+coefficientTerm1116;
coefficientTerm1118=coefficientTerm1105+coefficientTerm1112;
coefficientTerm1119=coefficientTerm1107+coefficientTerm1114;
coefficientTerm1136=coefficientTerm1008*3;
coefficientTerm1137=coefficientTerm1022*3;
coefficientTerm1138=coefficientTerm1014*3;
coefficientTerm1139=coefficientTerm1023*3;
coefficientTerm1140=coefficientTerm1012*3;
coefficientTerm1141=coefficientTerm1015*3;
coefficientTerm1142=coefficientTerm1021*3;
coefficientTerm1143=coefficientTerm1019*3;
coefficientTerm1160=coefficientTerm1056*3;
coefficientTerm1161=coefficientTerm1070*3;
coefficientTerm1162=coefficientTerm1062*3;
coefficientTerm1163=coefficientTerm1071*3;
coefficientTerm1164=coefficientTerm1060*3;
coefficientTerm1165=coefficientTerm1063*3;
coefficientTerm1166=coefficientTerm1069*3;
coefficientTerm1167=coefficientTerm1067*3;
coefficientTerm1184=coefficientTerm1104*3;
coefficientTerm1185=coefficientTerm1118*3;
coefficientTerm1186=coefficientTerm1110*3;
coefficientTerm1187=coefficientTerm1119*3;
coefficientTerm1188=coefficientTerm1108*3;
coefficientTerm1189=coefficientTerm1111*3;
coefficientTerm1190=coefficientTerm1117*3;
coefficientTerm1191=coefficientTerm1115*3;
coefficientTerm1204=coefficientTerm0743+coefficientTerm1136;
coefficientTerm1205=coefficientTerm0950+coefficientTerm1137;
coefficientTerm1206=coefficientTerm0951+coefficientTerm1138;
coefficientTerm1207=coefficientTerm0949+coefficientTerm1139;
coefficientTerm1208=coefficientTerm0738+coefficientTerm1141;
coefficientTerm1209=coefficientTerm0948+coefficientTerm1142;
coefficientTerm1222=coefficientTerm0785+coefficientTerm1160;
coefficientTerm1223=coefficientTerm0962+coefficientTerm1161;
coefficientTerm1224=coefficientTerm0963+coefficientTerm1162;
coefficientTerm1225=coefficientTerm0961+coefficientTerm1163;
coefficientTerm1226=coefficientTerm0780+coefficientTerm1165;
coefficientTerm1227=coefficientTerm0960+coefficientTerm1166;
coefficientTerm1240=coefficientTerm0827+coefficientTerm1184;
coefficientTerm1241=coefficientTerm0974+coefficientTerm1185;
coefficientTerm1242=coefficientTerm0975+coefficientTerm1186;
coefficientTerm1243=coefficientTerm0973+coefficientTerm1187;
coefficientTerm1244=coefficientTerm0822+coefficientTerm1189;
coefficientTerm1245=coefficientTerm0972+coefficientTerm1190;
coefficientTerm1270=coefficientTerm0658*omegaY;
coefficientTerm1271=coefficientTerm0656*omegaY;
coefficientTerm1272=coefficientTerm0657*omegaY;
coefficientTerm1273=coefficientTerm0655*omegaY;
coefficientTerm1274=coefficientTerm0287*coefficientTerm0661;
coefficientTerm1275=coefficientTerm0287*coefficientTerm0660;
coefficientTerm1276=coefficientTerm0287*coefficientTerm0662;
coefficientTerm1277=coefficientTerm0287*coefficientTerm0659;
coefficientTerm1278=coefficientTerm1270+coefficientTerm1274;
coefficientTerm1279=coefficientTerm1271+coefficientTerm1275;
coefficientTerm1280=coefficientTerm1272+coefficientTerm1276;
coefficientTerm1281=coefficientTerm1273+coefficientTerm1277;
coefficientTerm1306=coefficientTerm0670*omegaY;
coefficientTerm1307=coefficientTerm0668*omegaY;
coefficientTerm1308=coefficientTerm0669*omegaY;
coefficientTerm1309=coefficientTerm0667*omegaY;
coefficientTerm1310=coefficientTerm0287*coefficientTerm0673;
coefficientTerm1311=coefficientTerm0287*coefficientTerm0672;
coefficientTerm1312=coefficientTerm0287*coefficientTerm0674;
coefficientTerm1313=coefficientTerm0287*coefficientTerm0671;
coefficientTerm1314=coefficientTerm1306+coefficientTerm1310;
coefficientTerm1315=coefficientTerm1307+coefficientTerm1311;
coefficientTerm1316=coefficientTerm1308+coefficientTerm1312;
coefficientTerm1317=coefficientTerm1309+coefficientTerm1313;
coefficientTerm1342=coefficientTerm0682*omegaY;
coefficientTerm1343=coefficientTerm0680*omegaY;
coefficientTerm1344=coefficientTerm0681*omegaY;
coefficientTerm1345=coefficientTerm0679*omegaY;
coefficientTerm1346=coefficientTerm0287*coefficientTerm0685;
coefficientTerm1347=coefficientTerm0287*coefficientTerm0684;
coefficientTerm1348=coefficientTerm0287*coefficientTerm0686;
coefficientTerm1349=coefficientTerm0287*coefficientTerm0683;
coefficientTerm1350=coefficientTerm1342+coefficientTerm1346;
coefficientTerm1351=coefficientTerm1343+coefficientTerm1347;
coefficientTerm1352=coefficientTerm1344+coefficientTerm1348;
coefficientTerm1353=coefficientTerm1345+coefficientTerm1349;
coefficientTerm1362=coefficientTerm1206+coefficientTerm1278;
coefficientTerm1363=coefficientTerm1207+coefficientTerm1279;
coefficientTerm1364=coefficientTerm1209+coefficientTerm1280;
coefficientTerm1365=coefficientTerm1205+coefficientTerm1281;
coefficientTerm1374=coefficientTerm1224+coefficientTerm1314;
coefficientTerm1375=coefficientTerm1225+coefficientTerm1315;
coefficientTerm1376=coefficientTerm1227+coefficientTerm1316;
coefficientTerm1377=coefficientTerm1223+coefficientTerm1317;
coefficientTerm1386=coefficientTerm1242+coefficientTerm1350;
coefficientTerm1387=coefficientTerm1243+coefficientTerm1351;
coefficientTerm1388=coefficientTerm1245+coefficientTerm1352;
coefficientTerm1389=coefficientTerm1241+coefficientTerm1353;
coefficientTerm1390=cableOmegaY*cableZ;
coefficientTerm1391=cableOmegaZ*cableY;
coefficientTerm1392=coefficientTerm1391*(-1);
coefficientTerm1393=coefficientTerm1390+coefficientTerm1392;
coefficientTerm1394=cableOmegaZ*cableX;
coefficientTerm1395=cableOmegaX*cableZ;
coefficientTerm1396=coefficientTerm1395*(-1);
coefficientTerm1397=coefficientTerm1394+coefficientTerm1396;
coefficientTerm1398=cableOmegaX*cableY;
coefficientTerm1399=cableOmegaY*cableX;
coefficientTerm1400=coefficientTerm1399*(-1);
coefficientTerm1401=coefficientTerm1398+coefficientTerm1400;
coefficientTerm1402=cableY*rotation33;
coefficientTerm1403=cableZ*rotation23;
coefficientTerm1404=coefficientTerm1403*(-1);
coefficientTerm1405=coefficientTerm1402+coefficientTerm1404;
coefficientTerm1406=cableZ*rotation13;
coefficientTerm1407=cableX*rotation33;
coefficientTerm1408=coefficientTerm1407*(-1);
coefficientTerm1409=coefficientTerm1406+coefficientTerm1408;
coefficientTerm1410=cableX*rotation23;
coefficientTerm1411=cableY*rotation13;
coefficientTerm1412=coefficientTerm1411*(-1);
coefficientTerm1413=coefficientTerm1410+coefficientTerm1412;
coefficientTerm1414=-1/massLength;
coefficientTerm1415=coefficientTerm1405*coefficientTerm1414;
coefficientTerm1416=coefficientTerm1409*coefficientTerm1414;
coefficientTerm1417=coefficientTerm1413*coefficientTerm1414;
coefficientTerm1418=cableOmegaY*coefficientTerm1401;
coefficientTerm1419=cableOmegaZ*coefficientTerm1397;
coefficientTerm1420=coefficientTerm1419*(-1);
coefficientTerm1421=coefficientTerm1418+coefficientTerm1420;
coefficientTerm1422=cableOmegaZ*coefficientTerm1393;
coefficientTerm1423=cableOmegaX*coefficientTerm1401;
coefficientTerm1424=coefficientTerm1423*(-1);
coefficientTerm1425=coefficientTerm1422+coefficientTerm1424;
coefficientTerm1426=cableOmegaX*coefficientTerm1397;
coefficientTerm1427=cableOmegaY*coefficientTerm1393;
coefficientTerm1428=coefficientTerm1427*(-1);
coefficientTerm1429=coefficientTerm1426+coefficientTerm1428;
coefficientTerm1430=cableZ*coefficientTerm1416;
coefficientTerm1431=cableY*coefficientTerm1417;
coefficientTerm1432=coefficientTerm1431*(-1);
coefficientTerm1433=coefficientTerm1430+coefficientTerm1432;
coefficientTerm1434=cableX*coefficientTerm1417;
coefficientTerm1435=cableZ*coefficientTerm1415;
coefficientTerm1436=coefficientTerm1435*(-1);
coefficientTerm1437=coefficientTerm1434+coefficientTerm1436;
coefficientTerm1438=cableY*coefficientTerm1415;
coefficientTerm1439=cableX*coefficientTerm1416;
coefficientTerm1440=coefficientTerm1439*(-1);
coefficientTerm1441=coefficientTerm1438+coefficientTerm1440;
coefficientTerm1442=cableY*coefficientTerm0315;
coefficientTerm1443=cableZ*coefficientTerm0306;
coefficientTerm1444=coefficientTerm1443*(-1);
coefficientTerm1445=coefficientTerm1442+coefficientTerm1444;
coefficientTerm1446=cableZ*coefficientTerm0297;
coefficientTerm1447=cableX*coefficientTerm0315;
coefficientTerm1448=coefficientTerm1447*(-1);
coefficientTerm1449=coefficientTerm1446+coefficientTerm1448;
coefficientTerm1450=cableX*coefficientTerm0306;
coefficientTerm1451=cableY*coefficientTerm0297;
coefficientTerm1452=coefficientTerm1451*(-1);
coefficientTerm1453=coefficientTerm1450+coefficientTerm1452;
coefficientTerm1454=coefficientTerm1397*rotation33;
coefficientTerm1455=coefficientTerm1401*rotation23;
coefficientTerm1456=coefficientTerm1455*(-1);
coefficientTerm1457=coefficientTerm1454+coefficientTerm1456;
coefficientTerm1458=coefficientTerm1401*rotation13;
coefficientTerm1459=coefficientTerm1393*rotation33;
coefficientTerm1460=coefficientTerm1459*(-1);
coefficientTerm1461=coefficientTerm1458+coefficientTerm1460;
coefficientTerm1462=coefficientTerm1393*rotation23;
coefficientTerm1463=coefficientTerm1397*rotation13;
coefficientTerm1464=coefficientTerm1463*(-1);
coefficientTerm1465=coefficientTerm1462+coefficientTerm1464;
coefficientTerm1466=coefficientTerm1445+coefficientTerm1457;
coefficientTerm1467=coefficientTerm1449+coefficientTerm1461;
coefficientTerm1468=coefficientTerm1453+coefficientTerm1465;
coefficientTerm1469=coefficientTerm1414*coefficientTerm1466;
coefficientTerm1470=coefficientTerm1414*coefficientTerm1467;
coefficientTerm1471=coefficientTerm1414*coefficientTerm1468;
coefficientTerm1472=cableOmegaY*coefficientTerm1429;
coefficientTerm1473=cableOmegaY*coefficientTerm1441;
coefficientTerm1474=cableOmegaZ*coefficientTerm1425;
coefficientTerm1475=cableOmegaZ*coefficientTerm1437;
coefficientTerm1476=coefficientTerm1474*(-1);
coefficientTerm1477=coefficientTerm1475*(-1);
coefficientTerm1478=coefficientTerm1472+coefficientTerm1476;
coefficientTerm1479=coefficientTerm1473+coefficientTerm1477;
coefficientTerm1480=cableOmegaZ*coefficientTerm1421;
coefficientTerm1481=cableOmegaZ*coefficientTerm1433;
coefficientTerm1482=cableOmegaX*coefficientTerm1429;
coefficientTerm1483=cableOmegaX*coefficientTerm1441;
coefficientTerm1484=coefficientTerm1482*(-1);
coefficientTerm1485=coefficientTerm1483*(-1);
end

function [coefficientTerm1486,coefficientTerm1494,coefficientTerm1526,coefficientTerm1527,coefficientTerm1528,coefficientTerm1610, ...
    coefficientTerm1611,coefficientTerm1612,coefficientTerm1613,coefficientTerm1614,coefficientTerm1615,coefficientTerm1616, ...
    coefficientTerm1617,coefficientTerm1618,coefficientTerm1619,coefficientTerm1620,coefficientTerm1621,coefficientTerm1628, ...
    coefficientTerm1636,coefficientTerm1644,coefficientTerm1671,coefficientTerm1673,coefficientTerm1675,coefficientTerm1694, ...
    coefficientTerm1695,coefficientTerm1696,coefficientTerm1709,coefficientTerm1710,coefficientTerm1711,coefficientTerm1712, ...
    coefficientTerm1714,coefficientTerm1715,coefficientTerm1716,coefficientTerm1722,coefficientTerm1723,coefficientTerm1724, ...
    coefficientTerm1725]=dagBlock05(coefficientTerm1480,coefficientTerm1484,coefficientTerm1481,coefficientTerm1485,cableOmegaX,coefficientTerm1425, ...
    coefficientTerm1437,cableOmegaY,coefficientTerm1421,coefficientTerm1433,coefficientTerm1401,coefficientTerm1416, ...
    coefficientTerm1397,coefficientTerm1417,coefficientTerm1393,coefficientTerm1415,coefficientTerm1479,cableZ, ...
    coefficientTerm1470,cableY,coefficientTerm1471,cableX,coefficientTerm1469,coefficientTerm0362, ...
    coefficientTerm0402,coefficientTerm0364,coefficientTerm0347,coefficientTerm0399,coefficientTerm0349,coefficientTerm0332, ...
    coefficientTerm0396,coefficientTerm0334,coefficientTerm0315,coefficientTerm0306,coefficientTerm0297,rotation33, ...
    coefficientTerm1429,rotation23,coefficientTerm1441,rotation13,coefficientTerm1414,cableOmegaZ, ...
    coefficientTerm1478)
coefficientTerm1486=coefficientTerm1480+coefficientTerm1484;
coefficientTerm1487=coefficientTerm1481+coefficientTerm1485;
coefficientTerm1488=cableOmegaX*coefficientTerm1425;
coefficientTerm1489=cableOmegaX*coefficientTerm1437;
coefficientTerm1490=cableOmegaY*coefficientTerm1421;
coefficientTerm1491=cableOmegaY*coefficientTerm1433;
coefficientTerm1492=coefficientTerm1490*(-1);
coefficientTerm1493=coefficientTerm1491*(-1);
coefficientTerm1494=coefficientTerm1488+coefficientTerm1492;
coefficientTerm1495=coefficientTerm1489+coefficientTerm1493;
coefficientTerm1496=coefficientTerm1401*coefficientTerm1416;
coefficientTerm1497=coefficientTerm1397*coefficientTerm1417;
coefficientTerm1498=coefficientTerm1497*(-1);
coefficientTerm1499=coefficientTerm1496+coefficientTerm1498;
coefficientTerm1500=coefficientTerm1393*coefficientTerm1417;
coefficientTerm1501=coefficientTerm1401*coefficientTerm1415;
coefficientTerm1502=coefficientTerm1501*(-1);
coefficientTerm1503=coefficientTerm1500+coefficientTerm1502;
coefficientTerm1504=coefficientTerm1397*coefficientTerm1415;
coefficientTerm1505=coefficientTerm1393*coefficientTerm1416;
coefficientTerm1506=coefficientTerm1505*(-1);
coefficientTerm1507=coefficientTerm1504+coefficientTerm1506;
coefficientTerm1508=coefficientTerm1499*2;
coefficientTerm1509=coefficientTerm1503*2;
coefficientTerm1510=coefficientTerm1507*2;
coefficientTerm1511=coefficientTerm1479+coefficientTerm1508;
coefficientTerm1512=coefficientTerm1487+coefficientTerm1509;
coefficientTerm1513=coefficientTerm1495+coefficientTerm1510;
coefficientTerm1514=cableZ*coefficientTerm1470;
coefficientTerm1515=cableY*coefficientTerm1471;
coefficientTerm1516=coefficientTerm1515*(-1);
coefficientTerm1517=coefficientTerm1514+coefficientTerm1516;
coefficientTerm1518=cableX*coefficientTerm1471;
coefficientTerm1519=cableZ*coefficientTerm1469;
coefficientTerm1520=coefficientTerm1519*(-1);
coefficientTerm1521=coefficientTerm1518+coefficientTerm1520;
coefficientTerm1522=cableY*coefficientTerm1469;
coefficientTerm1523=cableX*coefficientTerm1470;
coefficientTerm1524=coefficientTerm1523*(-1);
coefficientTerm1525=coefficientTerm1522+coefficientTerm1524;
coefficientTerm1526=coefficientTerm1511+coefficientTerm1517;
coefficientTerm1527=coefficientTerm1512+coefficientTerm1521;
coefficientTerm1528=coefficientTerm1513+coefficientTerm1525;
coefficientTerm1529=cableY*coefficientTerm0362;
coefficientTerm1530=cableY*coefficientTerm0402;
coefficientTerm1531=cableY*coefficientTerm0364;
coefficientTerm1532=cableZ*coefficientTerm0347;
coefficientTerm1533=cableZ*coefficientTerm0399;
coefficientTerm1534=cableZ*coefficientTerm0349;
coefficientTerm1535=coefficientTerm1532*(-1);
coefficientTerm1536=coefficientTerm1533*(-1);
coefficientTerm1537=coefficientTerm1534*(-1);
coefficientTerm1538=coefficientTerm1529+coefficientTerm1535;
coefficientTerm1539=coefficientTerm1530+coefficientTerm1536;
coefficientTerm1540=coefficientTerm1531+coefficientTerm1537;
coefficientTerm1541=cableZ*coefficientTerm0332;
coefficientTerm1542=cableZ*coefficientTerm0396;
coefficientTerm1543=cableZ*coefficientTerm0334;
coefficientTerm1544=cableX*coefficientTerm0362;
coefficientTerm1545=cableX*coefficientTerm0402;
coefficientTerm1546=cableX*coefficientTerm0364;
coefficientTerm1547=coefficientTerm1544*(-1);
coefficientTerm1548=coefficientTerm1545*(-1);
coefficientTerm1549=coefficientTerm1546*(-1);
coefficientTerm1550=coefficientTerm1541+coefficientTerm1547;
coefficientTerm1551=coefficientTerm1542+coefficientTerm1548;
coefficientTerm1552=coefficientTerm1543+coefficientTerm1549;
coefficientTerm1553=cableX*coefficientTerm0347;
coefficientTerm1554=cableX*coefficientTerm0399;
coefficientTerm1555=cableX*coefficientTerm0349;
coefficientTerm1556=cableY*coefficientTerm0332;
coefficientTerm1557=cableY*coefficientTerm0396;
coefficientTerm1558=cableY*coefficientTerm0334;
coefficientTerm1559=coefficientTerm1556*(-1);
coefficientTerm1560=coefficientTerm1557*(-1);
coefficientTerm1561=coefficientTerm1558*(-1);
coefficientTerm1562=coefficientTerm1553+coefficientTerm1559;
coefficientTerm1563=coefficientTerm1554+coefficientTerm1560;
coefficientTerm1564=coefficientTerm1555+coefficientTerm1561;
coefficientTerm1565=coefficientTerm0315*coefficientTerm1397;
coefficientTerm1566=coefficientTerm0306*coefficientTerm1401;
coefficientTerm1567=coefficientTerm1566*(-1);
coefficientTerm1568=coefficientTerm1565+coefficientTerm1567;
coefficientTerm1569=coefficientTerm0297*coefficientTerm1401;
coefficientTerm1570=coefficientTerm0315*coefficientTerm1393;
coefficientTerm1571=coefficientTerm1570*(-1);
coefficientTerm1572=coefficientTerm1569+coefficientTerm1571;
coefficientTerm1573=coefficientTerm0306*coefficientTerm1393;
coefficientTerm1574=coefficientTerm0297*coefficientTerm1397;
coefficientTerm1575=coefficientTerm1574*(-1);
coefficientTerm1576=coefficientTerm1573+coefficientTerm1575;
coefficientTerm1577=coefficientTerm1568*2;
coefficientTerm1578=coefficientTerm1572*2;
coefficientTerm1579=coefficientTerm1576*2;
coefficientTerm1580=coefficientTerm1539+coefficientTerm1577;
coefficientTerm1581=coefficientTerm1551+coefficientTerm1578;
coefficientTerm1582=coefficientTerm1563+coefficientTerm1579;
coefficientTerm1583=coefficientTerm1425*rotation33;
coefficientTerm1584=coefficientTerm1437*rotation33;
coefficientTerm1585=coefficientTerm1429*rotation23;
coefficientTerm1586=coefficientTerm1441*rotation23;
coefficientTerm1587=coefficientTerm1585*(-1);
coefficientTerm1588=coefficientTerm1586*(-1);
coefficientTerm1589=coefficientTerm1583+coefficientTerm1587;
coefficientTerm1590=coefficientTerm1584+coefficientTerm1588;
coefficientTerm1591=coefficientTerm1429*rotation13;
coefficientTerm1592=coefficientTerm1441*rotation13;
coefficientTerm1593=coefficientTerm1421*rotation33;
coefficientTerm1594=coefficientTerm1433*rotation33;
coefficientTerm1595=coefficientTerm1593*(-1);
coefficientTerm1596=coefficientTerm1594*(-1);
coefficientTerm1597=coefficientTerm1591+coefficientTerm1595;
coefficientTerm1598=coefficientTerm1592+coefficientTerm1596;
coefficientTerm1599=coefficientTerm1421*rotation23;
coefficientTerm1600=coefficientTerm1433*rotation23;
coefficientTerm1601=coefficientTerm1425*rotation13;
coefficientTerm1602=coefficientTerm1437*rotation13;
coefficientTerm1603=coefficientTerm1601*(-1);
coefficientTerm1604=coefficientTerm1602*(-1);
coefficientTerm1605=coefficientTerm1599+coefficientTerm1603;
coefficientTerm1606=coefficientTerm1600+coefficientTerm1604;
coefficientTerm1607=coefficientTerm1580+coefficientTerm1589;
coefficientTerm1608=coefficientTerm1581+coefficientTerm1597;
coefficientTerm1609=coefficientTerm1582+coefficientTerm1605;
coefficientTerm1610=coefficientTerm1414*coefficientTerm1538;
coefficientTerm1611=coefficientTerm1414*coefficientTerm1607;
coefficientTerm1612=coefficientTerm1414*coefficientTerm1540;
coefficientTerm1613=coefficientTerm1414*coefficientTerm1590;
coefficientTerm1614=coefficientTerm1414*coefficientTerm1550;
coefficientTerm1615=coefficientTerm1414*coefficientTerm1608;
coefficientTerm1616=coefficientTerm1414*coefficientTerm1552;
coefficientTerm1617=coefficientTerm1414*coefficientTerm1598;
coefficientTerm1618=coefficientTerm1414*coefficientTerm1562;
coefficientTerm1619=coefficientTerm1414*coefficientTerm1609;
coefficientTerm1620=coefficientTerm1414*coefficientTerm1564;
coefficientTerm1621=coefficientTerm1414*coefficientTerm1606;
coefficientTerm1622=cableOmegaY*coefficientTerm1494;
coefficientTerm1623=cableOmegaY*coefficientTerm1528;
coefficientTerm1624=cableOmegaZ*coefficientTerm1486;
coefficientTerm1625=cableOmegaZ*coefficientTerm1527;
coefficientTerm1626=coefficientTerm1624*(-1);
coefficientTerm1627=coefficientTerm1625*(-1);
coefficientTerm1628=coefficientTerm1622+coefficientTerm1626;
coefficientTerm1629=coefficientTerm1623+coefficientTerm1627;
coefficientTerm1630=cableOmegaZ*coefficientTerm1478;
coefficientTerm1631=cableOmegaZ*coefficientTerm1526;
coefficientTerm1632=cableOmegaX*coefficientTerm1494;
coefficientTerm1633=cableOmegaX*coefficientTerm1528;
coefficientTerm1634=coefficientTerm1632*(-1);
coefficientTerm1635=coefficientTerm1633*(-1);
coefficientTerm1636=coefficientTerm1630+coefficientTerm1634;
coefficientTerm1637=coefficientTerm1631+coefficientTerm1635;
coefficientTerm1638=cableOmegaX*coefficientTerm1486;
coefficientTerm1639=cableOmegaX*coefficientTerm1527;
coefficientTerm1640=cableOmegaY*coefficientTerm1478;
coefficientTerm1641=cableOmegaY*coefficientTerm1526;
coefficientTerm1642=coefficientTerm1640*(-1);
coefficientTerm1643=coefficientTerm1641*(-1);
coefficientTerm1644=coefficientTerm1638+coefficientTerm1642;
coefficientTerm1645=coefficientTerm1639+coefficientTerm1643;
coefficientTerm1646=coefficientTerm1416*coefficientTerm1429;
coefficientTerm1647=coefficientTerm1416*coefficientTerm1441;
coefficientTerm1648=coefficientTerm1417*coefficientTerm1425;
coefficientTerm1649=coefficientTerm1417*coefficientTerm1437;
coefficientTerm1650=coefficientTerm1648*(-1);
coefficientTerm1651=coefficientTerm1649*(-1);
coefficientTerm1652=coefficientTerm1646+coefficientTerm1650;
coefficientTerm1653=coefficientTerm1647+coefficientTerm1651;
coefficientTerm1654=coefficientTerm1417*coefficientTerm1421;
coefficientTerm1655=coefficientTerm1417*coefficientTerm1433;
coefficientTerm1656=coefficientTerm1415*coefficientTerm1429;
coefficientTerm1657=coefficientTerm1415*coefficientTerm1441;
coefficientTerm1658=coefficientTerm1656*(-1);
coefficientTerm1659=coefficientTerm1657*(-1);
coefficientTerm1660=coefficientTerm1654+coefficientTerm1658;
coefficientTerm1661=coefficientTerm1655+coefficientTerm1659;
coefficientTerm1662=coefficientTerm1415*coefficientTerm1425;
coefficientTerm1663=coefficientTerm1415*coefficientTerm1437;
coefficientTerm1664=coefficientTerm1416*coefficientTerm1421;
coefficientTerm1665=coefficientTerm1416*coefficientTerm1433;
coefficientTerm1666=coefficientTerm1664*(-1);
coefficientTerm1667=coefficientTerm1665*(-1);
coefficientTerm1668=coefficientTerm1662+coefficientTerm1666;
coefficientTerm1669=coefficientTerm1663+coefficientTerm1667;
coefficientTerm1670=coefficientTerm1652*3;
coefficientTerm1671=coefficientTerm1653*3;
coefficientTerm1672=coefficientTerm1660*3;
coefficientTerm1673=coefficientTerm1661*3;
coefficientTerm1674=coefficientTerm1668*3;
coefficientTerm1675=coefficientTerm1669*3;
coefficientTerm1676=coefficientTerm1629+coefficientTerm1670;
coefficientTerm1677=coefficientTerm1637+coefficientTerm1672;
coefficientTerm1678=coefficientTerm1645+coefficientTerm1674;
coefficientTerm1679=coefficientTerm1401*coefficientTerm1470;
coefficientTerm1680=coefficientTerm1397*coefficientTerm1471;
coefficientTerm1681=coefficientTerm1680*(-1);
coefficientTerm1682=coefficientTerm1679+coefficientTerm1681;
coefficientTerm1683=coefficientTerm1393*coefficientTerm1471;
coefficientTerm1684=coefficientTerm1401*coefficientTerm1469;
coefficientTerm1685=coefficientTerm1684*(-1);
coefficientTerm1686=coefficientTerm1683+coefficientTerm1685;
coefficientTerm1687=coefficientTerm1397*coefficientTerm1469;
coefficientTerm1688=coefficientTerm1393*coefficientTerm1470;
coefficientTerm1689=coefficientTerm1688*(-1);
coefficientTerm1690=coefficientTerm1687+coefficientTerm1689;
coefficientTerm1691=coefficientTerm1682*3;
coefficientTerm1692=coefficientTerm1686*3;
coefficientTerm1693=coefficientTerm1690*3;
coefficientTerm1694=coefficientTerm1676+coefficientTerm1691;
coefficientTerm1695=coefficientTerm1677+coefficientTerm1692;
coefficientTerm1696=coefficientTerm1678+coefficientTerm1693;
coefficientTerm1697=cableZ*coefficientTerm1614;
coefficientTerm1698=cableZ*coefficientTerm1615;
coefficientTerm1699=cableZ*coefficientTerm1616;
coefficientTerm1700=cableZ*coefficientTerm1617;
coefficientTerm1701=cableY*coefficientTerm1618;
coefficientTerm1702=cableY*coefficientTerm1619;
coefficientTerm1703=cableY*coefficientTerm1620;
coefficientTerm1704=cableY*coefficientTerm1621;
coefficientTerm1705=coefficientTerm1701*(-1);
coefficientTerm1706=coefficientTerm1702*(-1);
coefficientTerm1707=coefficientTerm1703*(-1);
coefficientTerm1708=coefficientTerm1704*(-1);
coefficientTerm1709=coefficientTerm1697+coefficientTerm1705;
coefficientTerm1710=coefficientTerm1698+coefficientTerm1706;
coefficientTerm1711=coefficientTerm1699+coefficientTerm1707;
coefficientTerm1712=coefficientTerm1700+coefficientTerm1708;
coefficientTerm1713=cableX*coefficientTerm1618;
coefficientTerm1714=cableX*coefficientTerm1619;
coefficientTerm1715=cableX*coefficientTerm1620;
coefficientTerm1716=cableX*coefficientTerm1621;
coefficientTerm1717=cableZ*coefficientTerm1610;
coefficientTerm1718=cableZ*coefficientTerm1611;
coefficientTerm1719=cableZ*coefficientTerm1612;
coefficientTerm1720=cableZ*coefficientTerm1613;
coefficientTerm1721=coefficientTerm1717*(-1);
coefficientTerm1722=coefficientTerm1718*(-1);
coefficientTerm1723=coefficientTerm1719*(-1);
coefficientTerm1724=coefficientTerm1720*(-1);
coefficientTerm1725=coefficientTerm1713+coefficientTerm1721;
end

function [coefficientTerm1727,coefficientTerm1741,coefficientTerm1743,coefficientTerm1745,coefficientTerm1746,coefficientTerm1747, ...
    coefficientTerm1748,coefficientTerm1749,coefficientTerm1750,coefficientTerm1916,coefficientTerm1917,coefficientTerm1918, ...
    coefficientTerm1919,coefficientTerm1920,coefficientTerm1921,coefficientTerm1922,coefficientTerm1923,coefficientTerm1924, ...
    coefficientTerm1925,coefficientTerm1926,coefficientTerm1927,coefficientTerm1928,coefficientTerm1929,coefficientTerm1930, ...
    coefficientTerm1946,coefficientTerm1947,coefficientTerm1948,coefficientTerm1949,coefficientTerm1950,coefficientTerm1951, ...
    coefficientTerm1952,coefficientTerm1953,coefficientTerm1954,coefficientTerm1955,coefficientTerm1961,coefficientTerm1962, ...
    coefficientTerm1963,coefficientTerm1964,coefficientTerm1965]=dagBlock06(coefficientTerm1714,coefficientTerm1722,coefficientTerm1715,coefficientTerm1723,coefficientTerm1716,coefficientTerm1724, ...
    cableY,coefficientTerm1610,coefficientTerm1611,coefficientTerm1612,coefficientTerm1613,cableX, ...
    coefficientTerm1614,coefficientTerm1615,coefficientTerm1616,coefficientTerm1617,coefficientTerm1694,coefficientTerm1710, ...
    coefficientTerm1671,coefficientTerm1712,coefficientTerm1695,coefficientTerm1673,coefficientTerm1696,coefficientTerm1675, ...
    coefficientTerm0690,coefficientTerm0688,coefficientTerm0687,coefficientTerm0689,cableZ,coefficientTerm0678, ...
    coefficientTerm0676,coefficientTerm0675,coefficientTerm0677,coefficientTerm0666,coefficientTerm0664,coefficientTerm0663, ...
    coefficientTerm0665,coefficientTerm0362,coefficientTerm1397,coefficientTerm0402,coefficientTerm0364,coefficientTerm0347, ...
    coefficientTerm1401,coefficientTerm0399,coefficientTerm0349,coefficientTerm0332,coefficientTerm0396,coefficientTerm0334, ...
    coefficientTerm1393,coefficientTerm0315,coefficientTerm1425,coefficientTerm1437,coefficientTerm0306,coefficientTerm1429, ...
    coefficientTerm1441,coefficientTerm0297,coefficientTerm1421,coefficientTerm1433,coefficientTerm1486,rotation33, ...
    coefficientTerm1527,coefficientTerm1494,rotation23,coefficientTerm1528,rotation13,coefficientTerm1478, ...
    coefficientTerm1526,coefficientTerm1414,cableOmegaY,coefficientTerm1644,cableOmegaZ,coefficientTerm1636, ...
    coefficientTerm1725,coefficientTerm1628,coefficientTerm1709,coefficientTerm1711,cableOmegaX)
coefficientTerm1726=coefficientTerm1714+coefficientTerm1722;
coefficientTerm1727=coefficientTerm1715+coefficientTerm1723;
coefficientTerm1728=coefficientTerm1716+coefficientTerm1724;
coefficientTerm1729=cableY*coefficientTerm1610;
coefficientTerm1730=cableY*coefficientTerm1611;
coefficientTerm1731=cableY*coefficientTerm1612;
coefficientTerm1732=cableY*coefficientTerm1613;
coefficientTerm1733=cableX*coefficientTerm1614;
coefficientTerm1734=cableX*coefficientTerm1615;
coefficientTerm1735=cableX*coefficientTerm1616;
coefficientTerm1736=cableX*coefficientTerm1617;
coefficientTerm1737=coefficientTerm1733*(-1);
coefficientTerm1738=coefficientTerm1734*(-1);
coefficientTerm1739=coefficientTerm1735*(-1);
coefficientTerm1740=coefficientTerm1736*(-1);
coefficientTerm1741=coefficientTerm1729+coefficientTerm1737;
coefficientTerm1742=coefficientTerm1730+coefficientTerm1738;
coefficientTerm1743=coefficientTerm1731+coefficientTerm1739;
coefficientTerm1744=coefficientTerm1732+coefficientTerm1740;
coefficientTerm1745=coefficientTerm1694+coefficientTerm1710;
coefficientTerm1746=coefficientTerm1671+coefficientTerm1712;
coefficientTerm1747=coefficientTerm1695+coefficientTerm1726;
coefficientTerm1748=coefficientTerm1673+coefficientTerm1728;
coefficientTerm1749=coefficientTerm1696+coefficientTerm1742;
coefficientTerm1750=coefficientTerm1675+coefficientTerm1744;
coefficientTerm1751=cableY*coefficientTerm0690;
coefficientTerm1752=cableY*coefficientTerm0688;
coefficientTerm1753=cableY*coefficientTerm0687;
coefficientTerm1754=cableY*coefficientTerm0689;
coefficientTerm1755=cableZ*coefficientTerm0678;
coefficientTerm1756=cableZ*coefficientTerm0676;
coefficientTerm1757=cableZ*coefficientTerm0675;
coefficientTerm1758=cableZ*coefficientTerm0677;
coefficientTerm1759=coefficientTerm1755*(-1);
coefficientTerm1760=coefficientTerm1756*(-1);
coefficientTerm1761=coefficientTerm1757*(-1);
coefficientTerm1762=coefficientTerm1758*(-1);
coefficientTerm1763=coefficientTerm1751+coefficientTerm1759;
coefficientTerm1764=coefficientTerm1752+coefficientTerm1760;
coefficientTerm1765=coefficientTerm1753+coefficientTerm1761;
coefficientTerm1766=coefficientTerm1754+coefficientTerm1762;
coefficientTerm1767=cableZ*coefficientTerm0666;
coefficientTerm1768=cableZ*coefficientTerm0664;
coefficientTerm1769=cableZ*coefficientTerm0663;
coefficientTerm1770=cableZ*coefficientTerm0665;
coefficientTerm1771=cableX*coefficientTerm0690;
coefficientTerm1772=cableX*coefficientTerm0688;
coefficientTerm1773=cableX*coefficientTerm0687;
coefficientTerm1774=cableX*coefficientTerm0689;
coefficientTerm1775=coefficientTerm1771*(-1);
coefficientTerm1776=coefficientTerm1772*(-1);
coefficientTerm1777=coefficientTerm1773*(-1);
coefficientTerm1778=coefficientTerm1774*(-1);
coefficientTerm1779=coefficientTerm1767+coefficientTerm1775;
coefficientTerm1780=coefficientTerm1768+coefficientTerm1776;
coefficientTerm1781=coefficientTerm1769+coefficientTerm1777;
coefficientTerm1782=coefficientTerm1770+coefficientTerm1778;
coefficientTerm1783=cableX*coefficientTerm0678;
coefficientTerm1784=cableX*coefficientTerm0676;
coefficientTerm1785=cableX*coefficientTerm0675;
coefficientTerm1786=cableX*coefficientTerm0677;
coefficientTerm1787=cableY*coefficientTerm0666;
coefficientTerm1788=cableY*coefficientTerm0664;
coefficientTerm1789=cableY*coefficientTerm0663;
coefficientTerm1790=cableY*coefficientTerm0665;
coefficientTerm1791=coefficientTerm1787*(-1);
coefficientTerm1792=coefficientTerm1788*(-1);
coefficientTerm1793=coefficientTerm1789*(-1);
coefficientTerm1794=coefficientTerm1790*(-1);
coefficientTerm1795=coefficientTerm1783+coefficientTerm1791;
coefficientTerm1796=coefficientTerm1784+coefficientTerm1792;
coefficientTerm1797=coefficientTerm1785+coefficientTerm1793;
coefficientTerm1798=coefficientTerm1786+coefficientTerm1794;
coefficientTerm1799=coefficientTerm0362*coefficientTerm1397;
coefficientTerm1800=coefficientTerm0402*coefficientTerm1397;
coefficientTerm1801=coefficientTerm0364*coefficientTerm1397;
coefficientTerm1802=coefficientTerm0347*coefficientTerm1401;
coefficientTerm1803=coefficientTerm0399*coefficientTerm1401;
coefficientTerm1804=coefficientTerm0349*coefficientTerm1401;
coefficientTerm1805=coefficientTerm1802*(-1);
coefficientTerm1806=coefficientTerm1803*(-1);
coefficientTerm1807=coefficientTerm1804*(-1);
coefficientTerm1808=coefficientTerm1799+coefficientTerm1805;
coefficientTerm1809=coefficientTerm1800+coefficientTerm1806;
coefficientTerm1810=coefficientTerm1801+coefficientTerm1807;
coefficientTerm1811=coefficientTerm0332*coefficientTerm1401;
coefficientTerm1812=coefficientTerm0396*coefficientTerm1401;
coefficientTerm1813=coefficientTerm0334*coefficientTerm1401;
coefficientTerm1814=coefficientTerm0362*coefficientTerm1393;
coefficientTerm1815=coefficientTerm0402*coefficientTerm1393;
coefficientTerm1816=coefficientTerm0364*coefficientTerm1393;
coefficientTerm1817=coefficientTerm1814*(-1);
coefficientTerm1818=coefficientTerm1815*(-1);
coefficientTerm1819=coefficientTerm1816*(-1);
coefficientTerm1820=coefficientTerm1811+coefficientTerm1817;
coefficientTerm1821=coefficientTerm1812+coefficientTerm1818;
coefficientTerm1822=coefficientTerm1813+coefficientTerm1819;
coefficientTerm1823=coefficientTerm0347*coefficientTerm1393;
coefficientTerm1824=coefficientTerm0399*coefficientTerm1393;
coefficientTerm1825=coefficientTerm0349*coefficientTerm1393;
coefficientTerm1826=coefficientTerm0332*coefficientTerm1397;
coefficientTerm1827=coefficientTerm0396*coefficientTerm1397;
coefficientTerm1828=coefficientTerm0334*coefficientTerm1397;
coefficientTerm1829=coefficientTerm1826*(-1);
coefficientTerm1830=coefficientTerm1827*(-1);
coefficientTerm1831=coefficientTerm1828*(-1);
coefficientTerm1832=coefficientTerm1823+coefficientTerm1829;
coefficientTerm1833=coefficientTerm1824+coefficientTerm1830;
coefficientTerm1834=coefficientTerm1825+coefficientTerm1831;
coefficientTerm1835=coefficientTerm1808*3;
coefficientTerm1836=coefficientTerm1809*3;
coefficientTerm1837=coefficientTerm1810*3;
coefficientTerm1838=coefficientTerm1820*3;
coefficientTerm1839=coefficientTerm1821*3;
coefficientTerm1840=coefficientTerm1822*3;
coefficientTerm1841=coefficientTerm1832*3;
coefficientTerm1842=coefficientTerm1833*3;
coefficientTerm1843=coefficientTerm1834*3;
coefficientTerm1844=coefficientTerm1766+coefficientTerm1835;
coefficientTerm1845=coefficientTerm1764+coefficientTerm1836;
coefficientTerm1846=coefficientTerm1763+coefficientTerm1837;
coefficientTerm1847=coefficientTerm1782+coefficientTerm1838;
coefficientTerm1848=coefficientTerm1780+coefficientTerm1839;
coefficientTerm1849=coefficientTerm1779+coefficientTerm1840;
coefficientTerm1850=coefficientTerm1798+coefficientTerm1841;
coefficientTerm1851=coefficientTerm1796+coefficientTerm1842;
coefficientTerm1852=coefficientTerm1795+coefficientTerm1843;
coefficientTerm1853=coefficientTerm0315*coefficientTerm1425;
coefficientTerm1854=coefficientTerm0315*coefficientTerm1437;
coefficientTerm1855=coefficientTerm0306*coefficientTerm1429;
coefficientTerm1856=coefficientTerm0306*coefficientTerm1441;
coefficientTerm1857=coefficientTerm1855*(-1);
coefficientTerm1858=coefficientTerm1856*(-1);
coefficientTerm1859=coefficientTerm1853+coefficientTerm1857;
coefficientTerm1860=coefficientTerm1854+coefficientTerm1858;
coefficientTerm1861=coefficientTerm0297*coefficientTerm1429;
coefficientTerm1862=coefficientTerm0297*coefficientTerm1441;
coefficientTerm1863=coefficientTerm0315*coefficientTerm1421;
coefficientTerm1864=coefficientTerm0315*coefficientTerm1433;
coefficientTerm1865=coefficientTerm1863*(-1);
coefficientTerm1866=coefficientTerm1864*(-1);
coefficientTerm1867=coefficientTerm1861+coefficientTerm1865;
coefficientTerm1868=coefficientTerm1862+coefficientTerm1866;
coefficientTerm1869=coefficientTerm0306*coefficientTerm1421;
coefficientTerm1870=coefficientTerm0306*coefficientTerm1433;
coefficientTerm1871=coefficientTerm0297*coefficientTerm1425;
coefficientTerm1872=coefficientTerm0297*coefficientTerm1437;
coefficientTerm1873=coefficientTerm1871*(-1);
coefficientTerm1874=coefficientTerm1872*(-1);
coefficientTerm1875=coefficientTerm1869+coefficientTerm1873;
coefficientTerm1876=coefficientTerm1870+coefficientTerm1874;
coefficientTerm1877=coefficientTerm1859*3;
coefficientTerm1878=coefficientTerm1860*3;
coefficientTerm1879=coefficientTerm1867*3;
coefficientTerm1880=coefficientTerm1868*3;
coefficientTerm1881=coefficientTerm1875*3;
coefficientTerm1882=coefficientTerm1876*3;
coefficientTerm1883=coefficientTerm1845+coefficientTerm1877;
coefficientTerm1884=coefficientTerm1848+coefficientTerm1879;
coefficientTerm1885=coefficientTerm1851+coefficientTerm1881;
coefficientTerm1886=coefficientTerm1486*rotation33;
coefficientTerm1887=coefficientTerm1527*rotation33;
coefficientTerm1888=coefficientTerm1494*rotation23;
coefficientTerm1889=coefficientTerm1528*rotation23;
coefficientTerm1890=coefficientTerm1888*(-1);
coefficientTerm1891=coefficientTerm1889*(-1);
coefficientTerm1892=coefficientTerm1886+coefficientTerm1890;
coefficientTerm1893=coefficientTerm1887+coefficientTerm1891;
coefficientTerm1894=coefficientTerm1494*rotation13;
coefficientTerm1895=coefficientTerm1528*rotation13;
coefficientTerm1896=coefficientTerm1478*rotation33;
coefficientTerm1897=coefficientTerm1526*rotation33;
coefficientTerm1898=coefficientTerm1896*(-1);
coefficientTerm1899=coefficientTerm1897*(-1);
coefficientTerm1900=coefficientTerm1894+coefficientTerm1898;
coefficientTerm1901=coefficientTerm1895+coefficientTerm1899;
coefficientTerm1902=coefficientTerm1478*rotation23;
coefficientTerm1903=coefficientTerm1526*rotation23;
coefficientTerm1904=coefficientTerm1486*rotation13;
coefficientTerm1905=coefficientTerm1527*rotation13;
coefficientTerm1906=coefficientTerm1904*(-1);
coefficientTerm1907=coefficientTerm1905*(-1);
coefficientTerm1908=coefficientTerm1902+coefficientTerm1906;
coefficientTerm1909=coefficientTerm1903+coefficientTerm1907;
coefficientTerm1910=coefficientTerm1883+coefficientTerm1892;
coefficientTerm1911=coefficientTerm1878+coefficientTerm1893;
coefficientTerm1912=coefficientTerm1884+coefficientTerm1900;
coefficientTerm1913=coefficientTerm1880+coefficientTerm1901;
coefficientTerm1914=coefficientTerm1885+coefficientTerm1908;
coefficientTerm1915=coefficientTerm1882+coefficientTerm1909;
coefficientTerm1916=coefficientTerm1414*coefficientTerm1846;
coefficientTerm1917=coefficientTerm1414*coefficientTerm1910;
coefficientTerm1918=coefficientTerm1414*coefficientTerm1765;
coefficientTerm1919=coefficientTerm1414*coefficientTerm1844;
coefficientTerm1920=coefficientTerm1414*coefficientTerm1911;
coefficientTerm1921=coefficientTerm1414*coefficientTerm1849;
coefficientTerm1922=coefficientTerm1414*coefficientTerm1912;
coefficientTerm1923=coefficientTerm1414*coefficientTerm1781;
coefficientTerm1924=coefficientTerm1414*coefficientTerm1847;
coefficientTerm1925=coefficientTerm1414*coefficientTerm1913;
coefficientTerm1926=coefficientTerm1414*coefficientTerm1852;
coefficientTerm1927=coefficientTerm1414*coefficientTerm1914;
coefficientTerm1928=coefficientTerm1414*coefficientTerm1797;
coefficientTerm1929=coefficientTerm1414*coefficientTerm1850;
coefficientTerm1930=coefficientTerm1414*coefficientTerm1915;
coefficientTerm1931=cableOmegaY*coefficientTerm1644;
coefficientTerm1932=cableOmegaY*coefficientTerm1749;
coefficientTerm1933=cableOmegaY*coefficientTerm1750;
coefficientTerm1934=cableOmegaY*coefficientTerm1741;
coefficientTerm1935=cableOmegaY*coefficientTerm1743;
coefficientTerm1936=cableOmegaZ*coefficientTerm1636;
coefficientTerm1937=cableOmegaZ*coefficientTerm1747;
coefficientTerm1938=cableOmegaZ*coefficientTerm1748;
coefficientTerm1939=cableOmegaZ*coefficientTerm1725;
coefficientTerm1940=cableOmegaZ*coefficientTerm1727;
coefficientTerm1941=coefficientTerm1936*(-1);
coefficientTerm1942=coefficientTerm1937*(-1);
coefficientTerm1943=coefficientTerm1938*(-1);
coefficientTerm1944=coefficientTerm1939*(-1);
coefficientTerm1945=coefficientTerm1940*(-1);
coefficientTerm1946=coefficientTerm1931+coefficientTerm1941;
coefficientTerm1947=coefficientTerm1932+coefficientTerm1942;
coefficientTerm1948=coefficientTerm1933+coefficientTerm1943;
coefficientTerm1949=coefficientTerm1934+coefficientTerm1944;
coefficientTerm1950=coefficientTerm1935+coefficientTerm1945;
coefficientTerm1951=cableOmegaZ*coefficientTerm1628;
coefficientTerm1952=cableOmegaZ*coefficientTerm1745;
coefficientTerm1953=cableOmegaZ*coefficientTerm1746;
coefficientTerm1954=cableOmegaZ*coefficientTerm1709;
coefficientTerm1955=cableOmegaZ*coefficientTerm1711;
coefficientTerm1956=cableOmegaX*coefficientTerm1644;
coefficientTerm1957=cableOmegaX*coefficientTerm1749;
coefficientTerm1958=cableOmegaX*coefficientTerm1750;
coefficientTerm1959=cableOmegaX*coefficientTerm1741;
coefficientTerm1960=cableOmegaX*coefficientTerm1743;
coefficientTerm1961=coefficientTerm1956*(-1);
coefficientTerm1962=coefficientTerm1957*(-1);
coefficientTerm1963=coefficientTerm1958*(-1);
coefficientTerm1964=coefficientTerm1959*(-1);
coefficientTerm1965=coefficientTerm1960*(-1);
end

function [coefficientTerm1966,coefficientTerm1986,coefficientTerm2134,coefficientTerm2152,coefficientTerm2172,coefficientTerm2192, ...
    coefficientTerm2194,coefficientTerm2195,coefficientTerm2196,coefficientTerm2197,coefficientTerm2198,coefficientTerm2199, ...
    coefficientTerm2200,coefficientTerm2201,coefficientTerm2202,coefficientTerm2203,coefficientTerm2204,coefficientTerm2205]=dagBlock07(coefficientTerm1951,coefficientTerm1961,coefficientTerm1952,coefficientTerm1962,coefficientTerm1953,coefficientTerm1963, ...
    coefficientTerm1954,coefficientTerm1964,coefficientTerm1955,coefficientTerm1965,cableOmegaX,coefficientTerm1636, ...
    coefficientTerm1747,coefficientTerm1748,coefficientTerm1725,coefficientTerm1727,cableOmegaY,coefficientTerm1628, ...
    coefficientTerm1745,coefficientTerm1746,coefficientTerm1709,coefficientTerm1711,coefficientTerm1416,coefficientTerm1494, ...
    coefficientTerm1528,coefficientTerm1417,coefficientTerm1486,coefficientTerm1527,coefficientTerm1478,coefficientTerm1526, ...
    coefficientTerm1415,coefficientTerm1947,coefficientTerm1948,coefficientTerm1429,coefficientTerm1470,coefficientTerm1441, ...
    coefficientTerm1425,coefficientTerm1471,coefficientTerm1437,coefficientTerm1421,coefficientTerm1433,coefficientTerm1469, ...
    coefficientTerm1401,coefficientTerm1614,coefficientTerm1615,coefficientTerm1616,coefficientTerm1617,coefficientTerm1397, ...
    coefficientTerm1618,coefficientTerm1619,coefficientTerm1620,coefficientTerm1621,coefficientTerm1393,coefficientTerm1610, ...
    coefficientTerm1611,coefficientTerm1612,coefficientTerm1613,coefficientTerm1949,coefficientTerm1950,cableZ, ...
    coefficientTerm1921,coefficientTerm1922,coefficientTerm1923,coefficientTerm1924,coefficientTerm1925,cableY, ...
    coefficientTerm1926,coefficientTerm1927,coefficientTerm1928,coefficientTerm1929,coefficientTerm1930,cableX, ...
    coefficientTerm1916,coefficientTerm1917,coefficientTerm1918,coefficientTerm1919,coefficientTerm1920)
coefficientTerm1966=coefficientTerm1951+coefficientTerm1961;
coefficientTerm1967=coefficientTerm1952+coefficientTerm1962;
coefficientTerm1968=coefficientTerm1953+coefficientTerm1963;
coefficientTerm1969=coefficientTerm1954+coefficientTerm1964;
coefficientTerm1970=coefficientTerm1955+coefficientTerm1965;
coefficientTerm1971=cableOmegaX*coefficientTerm1636;
coefficientTerm1972=cableOmegaX*coefficientTerm1747;
coefficientTerm1973=cableOmegaX*coefficientTerm1748;
coefficientTerm1974=cableOmegaX*coefficientTerm1725;
coefficientTerm1975=cableOmegaX*coefficientTerm1727;
coefficientTerm1976=cableOmegaY*coefficientTerm1628;
coefficientTerm1977=cableOmegaY*coefficientTerm1745;
coefficientTerm1978=cableOmegaY*coefficientTerm1746;
coefficientTerm1979=cableOmegaY*coefficientTerm1709;
coefficientTerm1980=cableOmegaY*coefficientTerm1711;
coefficientTerm1981=coefficientTerm1976*(-1);
coefficientTerm1982=coefficientTerm1977*(-1);
coefficientTerm1983=coefficientTerm1978*(-1);
coefficientTerm1984=coefficientTerm1979*(-1);
coefficientTerm1985=coefficientTerm1980*(-1);
coefficientTerm1986=coefficientTerm1971+coefficientTerm1981;
coefficientTerm1987=coefficientTerm1972+coefficientTerm1982;
coefficientTerm1988=coefficientTerm1973+coefficientTerm1983;
coefficientTerm1989=coefficientTerm1974+coefficientTerm1984;
coefficientTerm1990=coefficientTerm1975+coefficientTerm1985;
coefficientTerm1991=coefficientTerm1416*coefficientTerm1494;
coefficientTerm1992=coefficientTerm1416*coefficientTerm1528;
coefficientTerm1993=coefficientTerm1417*coefficientTerm1486;
coefficientTerm1994=coefficientTerm1417*coefficientTerm1527;
coefficientTerm1995=coefficientTerm1993*(-1);
coefficientTerm1996=coefficientTerm1994*(-1);
coefficientTerm1997=coefficientTerm1991+coefficientTerm1995;
coefficientTerm1998=coefficientTerm1992+coefficientTerm1996;
coefficientTerm1999=coefficientTerm1417*coefficientTerm1478;
coefficientTerm2000=coefficientTerm1417*coefficientTerm1526;
coefficientTerm2001=coefficientTerm1415*coefficientTerm1494;
coefficientTerm2002=coefficientTerm1415*coefficientTerm1528;
coefficientTerm2003=coefficientTerm2001*(-1);
coefficientTerm2004=coefficientTerm2002*(-1);
coefficientTerm2005=coefficientTerm1999+coefficientTerm2003;
coefficientTerm2006=coefficientTerm2000+coefficientTerm2004;
coefficientTerm2007=coefficientTerm1415*coefficientTerm1486;
coefficientTerm2008=coefficientTerm1415*coefficientTerm1527;
coefficientTerm2009=coefficientTerm1416*coefficientTerm1478;
coefficientTerm2010=coefficientTerm1416*coefficientTerm1526;
coefficientTerm2011=coefficientTerm2009*(-1);
coefficientTerm2012=coefficientTerm2010*(-1);
coefficientTerm2013=coefficientTerm2007+coefficientTerm2011;
coefficientTerm2014=coefficientTerm2008+coefficientTerm2012;
coefficientTerm2015=coefficientTerm1997*4;
coefficientTerm2016=coefficientTerm1998*4;
coefficientTerm2017=coefficientTerm2005*4;
coefficientTerm2018=coefficientTerm2006*4;
coefficientTerm2019=coefficientTerm2013*4;
coefficientTerm2020=coefficientTerm2014*4;
coefficientTerm2021=coefficientTerm1947+coefficientTerm2015;
coefficientTerm2022=coefficientTerm1948+coefficientTerm2016;
coefficientTerm2023=coefficientTerm1967+coefficientTerm2017;
coefficientTerm2024=coefficientTerm1968+coefficientTerm2018;
coefficientTerm2025=coefficientTerm1987+coefficientTerm2019;
coefficientTerm2026=coefficientTerm1988+coefficientTerm2020;
coefficientTerm2027=coefficientTerm1429*coefficientTerm1470;
coefficientTerm2028=coefficientTerm1441*coefficientTerm1470;
coefficientTerm2029=coefficientTerm1425*coefficientTerm1471;
coefficientTerm2030=coefficientTerm1437*coefficientTerm1471;
coefficientTerm2031=coefficientTerm2029*(-1);
coefficientTerm2032=coefficientTerm2030*(-1);
coefficientTerm2033=coefficientTerm2027+coefficientTerm2031;
coefficientTerm2034=coefficientTerm2028+coefficientTerm2032;
coefficientTerm2035=coefficientTerm1421*coefficientTerm1471;
coefficientTerm2036=coefficientTerm1433*coefficientTerm1471;
coefficientTerm2037=coefficientTerm1429*coefficientTerm1469;
coefficientTerm2038=coefficientTerm1441*coefficientTerm1469;
coefficientTerm2039=coefficientTerm2037*(-1);
coefficientTerm2040=coefficientTerm2038*(-1);
coefficientTerm2041=coefficientTerm2035+coefficientTerm2039;
coefficientTerm2042=coefficientTerm2036+coefficientTerm2040;
coefficientTerm2043=coefficientTerm1425*coefficientTerm1469;
coefficientTerm2044=coefficientTerm1437*coefficientTerm1469;
coefficientTerm2045=coefficientTerm1421*coefficientTerm1470;
coefficientTerm2046=coefficientTerm1433*coefficientTerm1470;
coefficientTerm2047=coefficientTerm2045*(-1);
coefficientTerm2048=coefficientTerm2046*(-1);
coefficientTerm2049=coefficientTerm2043+coefficientTerm2047;
coefficientTerm2050=coefficientTerm2044+coefficientTerm2048;
coefficientTerm2051=coefficientTerm2033*6;
coefficientTerm2052=coefficientTerm2034*6;
coefficientTerm2053=coefficientTerm2041*6;
coefficientTerm2054=coefficientTerm2042*6;
coefficientTerm2055=coefficientTerm2049*6;
coefficientTerm2056=coefficientTerm2050*6;
coefficientTerm2057=coefficientTerm2021+coefficientTerm2051;
coefficientTerm2058=coefficientTerm2022+coefficientTerm2052;
coefficientTerm2059=coefficientTerm2023+coefficientTerm2053;
coefficientTerm2060=coefficientTerm2024+coefficientTerm2054;
coefficientTerm2061=coefficientTerm2025+coefficientTerm2055;
coefficientTerm2062=coefficientTerm2026+coefficientTerm2056;
coefficientTerm2063=coefficientTerm1401*coefficientTerm1614;
coefficientTerm2064=coefficientTerm1401*coefficientTerm1615;
coefficientTerm2065=coefficientTerm1401*coefficientTerm1616;
coefficientTerm2066=coefficientTerm1401*coefficientTerm1617;
coefficientTerm2067=coefficientTerm1397*coefficientTerm1618;
coefficientTerm2068=coefficientTerm1397*coefficientTerm1619;
coefficientTerm2069=coefficientTerm1397*coefficientTerm1620;
coefficientTerm2070=coefficientTerm1397*coefficientTerm1621;
coefficientTerm2071=coefficientTerm2067*(-1);
coefficientTerm2072=coefficientTerm2068*(-1);
coefficientTerm2073=coefficientTerm2069*(-1);
coefficientTerm2074=coefficientTerm2070*(-1);
coefficientTerm2075=coefficientTerm2063+coefficientTerm2071;
coefficientTerm2076=coefficientTerm2064+coefficientTerm2072;
coefficientTerm2077=coefficientTerm2065+coefficientTerm2073;
coefficientTerm2078=coefficientTerm2066+coefficientTerm2074;
coefficientTerm2079=coefficientTerm1393*coefficientTerm1618;
coefficientTerm2080=coefficientTerm1393*coefficientTerm1619;
coefficientTerm2081=coefficientTerm1393*coefficientTerm1620;
coefficientTerm2082=coefficientTerm1393*coefficientTerm1621;
coefficientTerm2083=coefficientTerm1401*coefficientTerm1610;
coefficientTerm2084=coefficientTerm1401*coefficientTerm1611;
coefficientTerm2085=coefficientTerm1401*coefficientTerm1612;
coefficientTerm2086=coefficientTerm1401*coefficientTerm1613;
coefficientTerm2087=coefficientTerm2083*(-1);
coefficientTerm2088=coefficientTerm2084*(-1);
coefficientTerm2089=coefficientTerm2085*(-1);
coefficientTerm2090=coefficientTerm2086*(-1);
coefficientTerm2091=coefficientTerm2079+coefficientTerm2087;
coefficientTerm2092=coefficientTerm2080+coefficientTerm2088;
coefficientTerm2093=coefficientTerm2081+coefficientTerm2089;
coefficientTerm2094=coefficientTerm2082+coefficientTerm2090;
coefficientTerm2095=coefficientTerm1397*coefficientTerm1610;
coefficientTerm2096=coefficientTerm1397*coefficientTerm1611;
coefficientTerm2097=coefficientTerm1397*coefficientTerm1612;
coefficientTerm2098=coefficientTerm1397*coefficientTerm1613;
coefficientTerm2099=coefficientTerm1393*coefficientTerm1614;
coefficientTerm2100=coefficientTerm1393*coefficientTerm1615;
coefficientTerm2101=coefficientTerm1393*coefficientTerm1616;
coefficientTerm2102=coefficientTerm1393*coefficientTerm1617;
coefficientTerm2103=coefficientTerm2099*(-1);
coefficientTerm2104=coefficientTerm2100*(-1);
coefficientTerm2105=coefficientTerm2101*(-1);
coefficientTerm2106=coefficientTerm2102*(-1);
coefficientTerm2107=coefficientTerm2095+coefficientTerm2103;
coefficientTerm2108=coefficientTerm2096+coefficientTerm2104;
coefficientTerm2109=coefficientTerm2097+coefficientTerm2105;
coefficientTerm2110=coefficientTerm2098+coefficientTerm2106;
coefficientTerm2111=coefficientTerm2075*4;
coefficientTerm2112=coefficientTerm2076*4;
coefficientTerm2113=coefficientTerm2077*4;
coefficientTerm2114=coefficientTerm2078*4;
coefficientTerm2115=coefficientTerm2091*4;
coefficientTerm2116=coefficientTerm2092*4;
coefficientTerm2117=coefficientTerm2093*4;
coefficientTerm2118=coefficientTerm2094*4;
coefficientTerm2119=coefficientTerm2107*4;
coefficientTerm2120=coefficientTerm2108*4;
coefficientTerm2121=coefficientTerm2109*4;
coefficientTerm2122=coefficientTerm2110*4;
coefficientTerm2123=coefficientTerm1949+coefficientTerm2111;
coefficientTerm2124=coefficientTerm2057+coefficientTerm2112;
coefficientTerm2125=coefficientTerm1950+coefficientTerm2113;
coefficientTerm2126=coefficientTerm2058+coefficientTerm2114;
coefficientTerm2127=coefficientTerm1969+coefficientTerm2115;
coefficientTerm2128=coefficientTerm2059+coefficientTerm2116;
coefficientTerm2129=coefficientTerm1970+coefficientTerm2117;
coefficientTerm2130=coefficientTerm2060+coefficientTerm2118;
coefficientTerm2131=coefficientTerm1989+coefficientTerm2119;
coefficientTerm2132=coefficientTerm2061+coefficientTerm2120;
coefficientTerm2133=coefficientTerm1990+coefficientTerm2121;
coefficientTerm2134=coefficientTerm2062+coefficientTerm2122;
coefficientTerm2135=cableZ*coefficientTerm1921;
coefficientTerm2136=cableZ*coefficientTerm1922;
coefficientTerm2137=cableZ*coefficientTerm1923;
coefficientTerm2138=cableZ*coefficientTerm1924;
coefficientTerm2139=cableZ*coefficientTerm1925;
coefficientTerm2140=cableY*coefficientTerm1926;
coefficientTerm2141=cableY*coefficientTerm1927;
coefficientTerm2142=cableY*coefficientTerm1928;
coefficientTerm2143=cableY*coefficientTerm1929;
coefficientTerm2144=cableY*coefficientTerm1930;
coefficientTerm2145=coefficientTerm2140*(-1);
coefficientTerm2146=coefficientTerm2141*(-1);
coefficientTerm2147=coefficientTerm2142*(-1);
coefficientTerm2148=coefficientTerm2143*(-1);
coefficientTerm2149=coefficientTerm2144*(-1);
coefficientTerm2150=coefficientTerm2135+coefficientTerm2145;
coefficientTerm2151=coefficientTerm2136+coefficientTerm2146;
coefficientTerm2152=coefficientTerm2137+coefficientTerm2147;
coefficientTerm2153=coefficientTerm2138+coefficientTerm2148;
coefficientTerm2154=coefficientTerm2139+coefficientTerm2149;
coefficientTerm2155=cableX*coefficientTerm1926;
coefficientTerm2156=cableX*coefficientTerm1927;
coefficientTerm2157=cableX*coefficientTerm1928;
coefficientTerm2158=cableX*coefficientTerm1929;
coefficientTerm2159=cableX*coefficientTerm1930;
coefficientTerm2160=cableZ*coefficientTerm1916;
coefficientTerm2161=cableZ*coefficientTerm1917;
coefficientTerm2162=cableZ*coefficientTerm1918;
coefficientTerm2163=cableZ*coefficientTerm1919;
coefficientTerm2164=cableZ*coefficientTerm1920;
coefficientTerm2165=coefficientTerm2160*(-1);
coefficientTerm2166=coefficientTerm2161*(-1);
coefficientTerm2167=coefficientTerm2162*(-1);
coefficientTerm2168=coefficientTerm2163*(-1);
coefficientTerm2169=coefficientTerm2164*(-1);
coefficientTerm2170=coefficientTerm2155+coefficientTerm2165;
coefficientTerm2171=coefficientTerm2156+coefficientTerm2166;
coefficientTerm2172=coefficientTerm2157+coefficientTerm2167;
coefficientTerm2173=coefficientTerm2158+coefficientTerm2168;
coefficientTerm2174=coefficientTerm2159+coefficientTerm2169;
coefficientTerm2175=cableY*coefficientTerm1916;
coefficientTerm2176=cableY*coefficientTerm1917;
coefficientTerm2177=cableY*coefficientTerm1918;
coefficientTerm2178=cableY*coefficientTerm1919;
coefficientTerm2179=cableY*coefficientTerm1920;
coefficientTerm2180=cableX*coefficientTerm1921;
coefficientTerm2181=cableX*coefficientTerm1922;
coefficientTerm2182=cableX*coefficientTerm1923;
coefficientTerm2183=cableX*coefficientTerm1924;
coefficientTerm2184=cableX*coefficientTerm1925;
coefficientTerm2185=coefficientTerm2180*(-1);
coefficientTerm2186=coefficientTerm2181*(-1);
coefficientTerm2187=coefficientTerm2182*(-1);
coefficientTerm2188=coefficientTerm2183*(-1);
coefficientTerm2189=coefficientTerm2184*(-1);
coefficientTerm2190=coefficientTerm2175+coefficientTerm2185;
coefficientTerm2191=coefficientTerm2176+coefficientTerm2186;
coefficientTerm2192=coefficientTerm2177+coefficientTerm2187;
coefficientTerm2193=coefficientTerm2178+coefficientTerm2188;
coefficientTerm2194=coefficientTerm2179+coefficientTerm2189;
coefficientTerm2195=coefficientTerm2125+coefficientTerm2150;
coefficientTerm2196=coefficientTerm2124+coefficientTerm2151;
coefficientTerm2197=coefficientTerm2123+coefficientTerm2153;
coefficientTerm2198=coefficientTerm2126+coefficientTerm2154;
coefficientTerm2199=coefficientTerm2129+coefficientTerm2170;
coefficientTerm2200=coefficientTerm2128+coefficientTerm2171;
coefficientTerm2201=coefficientTerm2127+coefficientTerm2173;
coefficientTerm2202=coefficientTerm2130+coefficientTerm2174;
coefficientTerm2203=coefficientTerm2133+coefficientTerm2190;
coefficientTerm2204=coefficientTerm2132+coefficientTerm2191;
coefficientTerm2205=coefficientTerm2131+coefficientTerm2193;
end

function [coefficientTerm2206,coefficientTerm2219,coefficientTerm2220,coefficientTerm2221,coefficientTerm2222,coefficientTerm2223, ...
    coefficientTerm2224,coefficientTerm2225,coefficientTerm2228,coefficientTerm2257,coefficientTerm2258,coefficientTerm2271, ...
    coefficientTerm2272,coefficientTerm2273,coefficientTerm2274,coefficientTerm2353,coefficientTerm2354,coefficientTerm2355, ...
    coefficientTerm2356,coefficientTerm2357,coefficientTerm2358,coefficientTerm2360,coefficientTerm2363,coefficientTerm2365, ...
    coefficientTerm2402,coefficientTerm2403,coefficientTerm2404,coefficientTerm2405,coefficientTerm2406,coefficientTerm2407, ...
    coefficientTerm2429,coefficientTerm2449,coefficientTerm2451,coefficientTerm2463,coefficientTerm2464,coefficientTerm2465, ...
    coefficientTerm2466,coefficientTerm2467,coefficientTerm2468]=dagBlock08(coefficientTerm2134,coefficientTerm2194,cableX,rotation13,cableY,rotation23, ...
    cableZ,rotation33,coefficientTerm1393,coefficientTerm1397,coefficientTerm1401,massLength, ...
    totalMass,gravity,coefficientTerm0297,coefficientTerm0306,coefficientTerm0315,coefficientTerm1421, ...
    coefficientTerm1433,coefficientTerm1425,coefficientTerm1437,coefficientTerm1429,coefficientTerm1441,coefficientTerm0332, ...
    coefficientTerm0396,coefficientTerm0334,coefficientTerm0347,coefficientTerm0399,coefficientTerm0349,coefficientTerm0362, ...
    coefficientTerm0402,coefficientTerm0364,coefficientTerm1478,coefficientTerm1526,coefficientTerm1486,coefficientTerm1527, ...
    coefficientTerm1494,coefficientTerm1528,coefficientTerm0666,coefficientTerm0664,coefficientTerm0663,coefficientTerm0665, ...
    coefficientTerm0678,coefficientTerm0676,coefficientTerm0675,coefficientTerm0677,coefficientTerm0690,coefficientTerm0688, ...
    coefficientTerm0687,coefficientTerm0689)
coefficientTerm2206=coefficientTerm2134+coefficientTerm2194;
coefficientTerm2207=cableX*rotation13;
coefficientTerm2208=cableY*rotation23;
coefficientTerm2209=coefficientTerm2207+coefficientTerm2208;
coefficientTerm2210=cableZ*rotation33;
coefficientTerm2211=coefficientTerm2209+coefficientTerm2210;
coefficientTerm2212=coefficientTerm1393*coefficientTerm1393;
coefficientTerm2213=coefficientTerm1397*coefficientTerm1397;
coefficientTerm2214=coefficientTerm2212+coefficientTerm2213;
coefficientTerm2215=coefficientTerm1401*coefficientTerm1401;
coefficientTerm2216=coefficientTerm2214+coefficientTerm2215;
coefficientTerm2217=coefficientTerm2216*massLength;
coefficientTerm2218=coefficientTerm2217*(-1);
coefficientTerm2219=coefficientTerm2211/totalMass;
coefficientTerm2220=coefficientTerm2218/totalMass;
coefficientTerm2221=cableX*coefficientTerm2219;
coefficientTerm2222=cableX*coefficientTerm2220;
coefficientTerm2223=cableY*coefficientTerm2219;
coefficientTerm2224=cableY*coefficientTerm2220;
coefficientTerm2225=cableZ*coefficientTerm2219;
coefficientTerm2226=cableZ*coefficientTerm2220;
coefficientTerm2227=gravity*(-1);
coefficientTerm2228=coefficientTerm2226+coefficientTerm2227;
coefficientTerm2229=cableX*coefficientTerm0297;
coefficientTerm2230=cableY*coefficientTerm0306;
coefficientTerm2231=coefficientTerm2229+coefficientTerm2230;
coefficientTerm2232=cableZ*coefficientTerm0315;
coefficientTerm2233=coefficientTerm2231+coefficientTerm2232;
coefficientTerm2234=coefficientTerm1393*rotation13;
coefficientTerm2235=coefficientTerm1397*rotation23;
coefficientTerm2236=coefficientTerm2234+coefficientTerm2235;
coefficientTerm2237=coefficientTerm1401*rotation33;
coefficientTerm2238=coefficientTerm2236+coefficientTerm2237;
coefficientTerm2239=coefficientTerm2233+coefficientTerm2238;
coefficientTerm2240=coefficientTerm1393*coefficientTerm1421;
coefficientTerm2241=coefficientTerm1393*coefficientTerm1433;
coefficientTerm2242=coefficientTerm1397*coefficientTerm1425;
coefficientTerm2243=coefficientTerm1397*coefficientTerm1437;
coefficientTerm2244=coefficientTerm2240+coefficientTerm2242;
coefficientTerm2245=coefficientTerm2241+coefficientTerm2243;
coefficientTerm2246=coefficientTerm1401*coefficientTerm1429;
coefficientTerm2247=coefficientTerm1401*coefficientTerm1441;
coefficientTerm2248=coefficientTerm2244+coefficientTerm2246;
coefficientTerm2249=coefficientTerm2245+coefficientTerm2247;
coefficientTerm2250=coefficientTerm2248+coefficientTerm2248;
coefficientTerm2251=coefficientTerm2249+coefficientTerm2249;
coefficientTerm2252=coefficientTerm2250*massLength;
coefficientTerm2253=coefficientTerm2251*massLength;
coefficientTerm2254=coefficientTerm2252*(-1);
coefficientTerm2255=coefficientTerm2253*(-1);
coefficientTerm2256=coefficientTerm2239+coefficientTerm2255;
coefficientTerm2257=coefficientTerm2256/totalMass;
coefficientTerm2258=coefficientTerm2254/totalMass;
coefficientTerm2259=cableX*coefficientTerm2257;
coefficientTerm2260=cableX*coefficientTerm2258;
coefficientTerm2261=cableY*coefficientTerm2257;
coefficientTerm2262=cableY*coefficientTerm2258;
coefficientTerm2265=coefficientTerm1393*coefficientTerm2219;
coefficientTerm2266=coefficientTerm1393*coefficientTerm2220;
coefficientTerm2267=coefficientTerm1397*coefficientTerm2219;
coefficientTerm2268=coefficientTerm1397*coefficientTerm2220;
coefficientTerm2271=coefficientTerm2259+coefficientTerm2265;
coefficientTerm2272=coefficientTerm2260+coefficientTerm2266;
coefficientTerm2273=coefficientTerm2261+coefficientTerm2267;
coefficientTerm2274=coefficientTerm2262+coefficientTerm2268;
coefficientTerm2277=cableX*coefficientTerm0332;
coefficientTerm2278=cableX*coefficientTerm0396;
coefficientTerm2279=cableX*coefficientTerm0334;
coefficientTerm2280=cableY*coefficientTerm0347;
coefficientTerm2281=cableY*coefficientTerm0399;
coefficientTerm2282=cableY*coefficientTerm0349;
coefficientTerm2283=coefficientTerm2277+coefficientTerm2280;
coefficientTerm2284=coefficientTerm2278+coefficientTerm2281;
coefficientTerm2285=coefficientTerm2279+coefficientTerm2282;
coefficientTerm2286=cableZ*coefficientTerm0362;
coefficientTerm2287=cableZ*coefficientTerm0402;
coefficientTerm2288=cableZ*coefficientTerm0364;
coefficientTerm2289=coefficientTerm2283+coefficientTerm2286;
coefficientTerm2290=coefficientTerm2284+coefficientTerm2287;
coefficientTerm2291=coefficientTerm2285+coefficientTerm2288;
coefficientTerm2292=coefficientTerm0297*coefficientTerm1393;
coefficientTerm2293=coefficientTerm0306*coefficientTerm1397;
coefficientTerm2294=coefficientTerm2292+coefficientTerm2293;
coefficientTerm2295=coefficientTerm0315*coefficientTerm1401;
coefficientTerm2296=coefficientTerm2294+coefficientTerm2295;
coefficientTerm2297=coefficientTerm2296*2;
coefficientTerm2298=coefficientTerm2290+coefficientTerm2297;
coefficientTerm2299=coefficientTerm1421*rotation13;
coefficientTerm2300=coefficientTerm1433*rotation13;
coefficientTerm2301=coefficientTerm1425*rotation23;
coefficientTerm2302=coefficientTerm1437*rotation23;
coefficientTerm2303=coefficientTerm2299+coefficientTerm2301;
coefficientTerm2304=coefficientTerm2300+coefficientTerm2302;
coefficientTerm2305=coefficientTerm1429*rotation33;
coefficientTerm2306=coefficientTerm1441*rotation33;
coefficientTerm2307=coefficientTerm2303+coefficientTerm2305;
coefficientTerm2308=coefficientTerm2304+coefficientTerm2306;
coefficientTerm2309=coefficientTerm2298+coefficientTerm2307;
coefficientTerm2310=coefficientTerm1393*coefficientTerm1478;
coefficientTerm2311=coefficientTerm1393*coefficientTerm1526;
coefficientTerm2312=coefficientTerm1397*coefficientTerm1486;
coefficientTerm2313=coefficientTerm1397*coefficientTerm1527;
coefficientTerm2314=coefficientTerm2310+coefficientTerm2312;
coefficientTerm2315=coefficientTerm2311+coefficientTerm2313;
coefficientTerm2316=coefficientTerm1401*coefficientTerm1494;
coefficientTerm2317=coefficientTerm1401*coefficientTerm1528;
coefficientTerm2318=coefficientTerm2314+coefficientTerm2316;
coefficientTerm2319=coefficientTerm2315+coefficientTerm2317;
coefficientTerm2320=coefficientTerm1421*coefficientTerm1421;
coefficientTerm2321=coefficientTerm1421*coefficientTerm1433;
coefficientTerm2322=coefficientTerm2321+coefficientTerm2321;
coefficientTerm2323=coefficientTerm1433*coefficientTerm1433;
coefficientTerm2324=coefficientTerm1425*coefficientTerm1425;
coefficientTerm2325=coefficientTerm1425*coefficientTerm1437;
coefficientTerm2326=coefficientTerm2325+coefficientTerm2325;
coefficientTerm2327=coefficientTerm1437*coefficientTerm1437;
coefficientTerm2328=coefficientTerm2320+coefficientTerm2324;
coefficientTerm2329=coefficientTerm2322+coefficientTerm2326;
coefficientTerm2330=coefficientTerm2323+coefficientTerm2327;
coefficientTerm2331=coefficientTerm1429*coefficientTerm1429;
coefficientTerm2332=coefficientTerm1429*coefficientTerm1441;
coefficientTerm2333=coefficientTerm2332+coefficientTerm2332;
coefficientTerm2334=coefficientTerm1441*coefficientTerm1441;
coefficientTerm2335=coefficientTerm2328+coefficientTerm2331;
coefficientTerm2336=coefficientTerm2329+coefficientTerm2333;
coefficientTerm2337=coefficientTerm2330+coefficientTerm2334;
coefficientTerm2338=coefficientTerm2335*2;
coefficientTerm2339=coefficientTerm2336*2;
coefficientTerm2340=coefficientTerm2337*2;
coefficientTerm2341=coefficientTerm2318+coefficientTerm2338;
coefficientTerm2342=coefficientTerm2319+coefficientTerm2339;
coefficientTerm2343=coefficientTerm2318+coefficientTerm2341;
coefficientTerm2344=coefficientTerm2319+coefficientTerm2342;
coefficientTerm2345=coefficientTerm2343*massLength;
coefficientTerm2346=coefficientTerm2344*massLength;
coefficientTerm2347=coefficientTerm2340*massLength;
coefficientTerm2348=coefficientTerm2345*(-1);
coefficientTerm2349=coefficientTerm2346*(-1);
coefficientTerm2350=coefficientTerm2347*(-1);
coefficientTerm2351=coefficientTerm2309+coefficientTerm2349;
coefficientTerm2352=coefficientTerm2308+coefficientTerm2350;
coefficientTerm2353=coefficientTerm2289/totalMass;
coefficientTerm2354=coefficientTerm2351/totalMass;
coefficientTerm2355=coefficientTerm2291/totalMass;
coefficientTerm2356=coefficientTerm2352/totalMass;
coefficientTerm2357=coefficientTerm2348/totalMass;
coefficientTerm2358=cableX*coefficientTerm2353;
coefficientTerm2359=cableX*coefficientTerm2354;
coefficientTerm2360=cableX*coefficientTerm2355;
coefficientTerm2361=cableX*coefficientTerm2356;
coefficientTerm2362=cableX*coefficientTerm2357;
coefficientTerm2363=cableY*coefficientTerm2353;
coefficientTerm2364=cableY*coefficientTerm2354;
coefficientTerm2365=cableY*coefficientTerm2355;
coefficientTerm2366=cableY*coefficientTerm2356;
coefficientTerm2367=cableY*coefficientTerm2357;
coefficientTerm2373=coefficientTerm2257*2;
coefficientTerm2374=coefficientTerm2258*2;
coefficientTerm2375=coefficientTerm1393*coefficientTerm2373;
coefficientTerm2376=coefficientTerm1393*coefficientTerm2374;
coefficientTerm2377=coefficientTerm1397*coefficientTerm2373;
coefficientTerm2378=coefficientTerm1397*coefficientTerm2374;
coefficientTerm2381=coefficientTerm2359+coefficientTerm2375;
coefficientTerm2382=coefficientTerm2362+coefficientTerm2376;
coefficientTerm2383=coefficientTerm2364+coefficientTerm2377;
coefficientTerm2384=coefficientTerm2367+coefficientTerm2378;
coefficientTerm2387=coefficientTerm1421*coefficientTerm2219;
coefficientTerm2388=coefficientTerm1421*coefficientTerm2220;
coefficientTerm2389=coefficientTerm1433*coefficientTerm2219;
coefficientTerm2390=coefficientTerm1433*coefficientTerm2220;
coefficientTerm2391=coefficientTerm2387+coefficientTerm2390;
coefficientTerm2392=coefficientTerm1425*coefficientTerm2219;
coefficientTerm2393=coefficientTerm1425*coefficientTerm2220;
coefficientTerm2394=coefficientTerm1437*coefficientTerm2219;
coefficientTerm2395=coefficientTerm1437*coefficientTerm2220;
coefficientTerm2396=coefficientTerm2392+coefficientTerm2395;
coefficientTerm2402=coefficientTerm2381+coefficientTerm2391;
coefficientTerm2403=coefficientTerm2382+coefficientTerm2388;
coefficientTerm2404=coefficientTerm2361+coefficientTerm2389;
coefficientTerm2405=coefficientTerm2383+coefficientTerm2396;
coefficientTerm2406=coefficientTerm2384+coefficientTerm2393;
coefficientTerm2407=coefficientTerm2366+coefficientTerm2394;
coefficientTerm2411=cableX*coefficientTerm0666;
coefficientTerm2412=cableX*coefficientTerm0664;
coefficientTerm2413=cableX*coefficientTerm0663;
coefficientTerm2414=cableX*coefficientTerm0665;
coefficientTerm2415=cableY*coefficientTerm0678;
coefficientTerm2416=cableY*coefficientTerm0676;
coefficientTerm2417=cableY*coefficientTerm0675;
coefficientTerm2418=cableY*coefficientTerm0677;
coefficientTerm2419=coefficientTerm2411+coefficientTerm2415;
coefficientTerm2420=coefficientTerm2412+coefficientTerm2416;
coefficientTerm2421=coefficientTerm2413+coefficientTerm2417;
coefficientTerm2422=coefficientTerm2414+coefficientTerm2418;
coefficientTerm2423=cableZ*coefficientTerm0690;
coefficientTerm2424=cableZ*coefficientTerm0688;
coefficientTerm2425=cableZ*coefficientTerm0687;
coefficientTerm2426=cableZ*coefficientTerm0689;
coefficientTerm2427=coefficientTerm2419+coefficientTerm2423;
coefficientTerm2428=coefficientTerm2420+coefficientTerm2424;
coefficientTerm2429=coefficientTerm2421+coefficientTerm2425;
coefficientTerm2430=coefficientTerm2422+coefficientTerm2426;
coefficientTerm2431=coefficientTerm0332*coefficientTerm1393;
coefficientTerm2432=coefficientTerm0396*coefficientTerm1393;
coefficientTerm2433=coefficientTerm0334*coefficientTerm1393;
coefficientTerm2434=coefficientTerm0347*coefficientTerm1397;
coefficientTerm2435=coefficientTerm0399*coefficientTerm1397;
coefficientTerm2436=coefficientTerm0349*coefficientTerm1397;
coefficientTerm2437=coefficientTerm2431+coefficientTerm2434;
coefficientTerm2438=coefficientTerm2432+coefficientTerm2435;
coefficientTerm2439=coefficientTerm2433+coefficientTerm2436;
coefficientTerm2440=coefficientTerm0362*coefficientTerm1401;
coefficientTerm2441=coefficientTerm0402*coefficientTerm1401;
coefficientTerm2442=coefficientTerm0364*coefficientTerm1401;
coefficientTerm2443=coefficientTerm2437+coefficientTerm2440;
coefficientTerm2444=coefficientTerm2438+coefficientTerm2441;
coefficientTerm2445=coefficientTerm2439+coefficientTerm2442;
coefficientTerm2446=coefficientTerm2443*3;
coefficientTerm2447=coefficientTerm2444*3;
coefficientTerm2448=coefficientTerm2445*3;
coefficientTerm2449=coefficientTerm2430+coefficientTerm2446;
coefficientTerm2450=coefficientTerm2428+coefficientTerm2447;
coefficientTerm2451=coefficientTerm2427+coefficientTerm2448;
coefficientTerm2452=coefficientTerm0297*coefficientTerm1421;
coefficientTerm2453=coefficientTerm0297*coefficientTerm1433;
coefficientTerm2454=coefficientTerm0306*coefficientTerm1425;
coefficientTerm2455=coefficientTerm0306*coefficientTerm1437;
coefficientTerm2456=coefficientTerm2452+coefficientTerm2454;
coefficientTerm2457=coefficientTerm2453+coefficientTerm2455;
coefficientTerm2458=coefficientTerm0315*coefficientTerm1429;
coefficientTerm2459=coefficientTerm0315*coefficientTerm1441;
coefficientTerm2460=coefficientTerm2456+coefficientTerm2458;
coefficientTerm2461=coefficientTerm2457+coefficientTerm2459;
coefficientTerm2462=coefficientTerm2460*3;
coefficientTerm2463=coefficientTerm2461*3;
coefficientTerm2464=coefficientTerm2450+coefficientTerm2462;
coefficientTerm2465=coefficientTerm1478*rotation13;
coefficientTerm2466=coefficientTerm1526*rotation13;
coefficientTerm2467=coefficientTerm1486*rotation23;
coefficientTerm2468=coefficientTerm1527*rotation23;
end

function [coefficientTerm2551,coefficientTerm2552,coefficientTerm2553,coefficientTerm2554,coefficientTerm2555,coefficientTerm2556, ...
    coefficientTerm2559,coefficientTerm2565,coefficientTerm2595,coefficientTerm2597,coefficientTerm2600,coefficientTerm2602, ...
    coefficientTerm2651,coefficientTerm2652,coefficientTerm2653,coefficientTerm2654,coefficientTerm2655,coefficientTerm2656, ...
    coefficientTerm2696,coefficientTerm2697,coefficientTerm2698,coefficientTerm2699,coefficientTerm2724,coefficientTerm2725, ...
    coefficientTerm2726,coefficientTerm2727,coefficientTerm2729,coefficientTerm2730,coefficientTerm2731,coefficientTerm2732, ...
    coefficientTerm2733,coefficientTerm2735,coefficientTerm2736,coefficientTerm2737,coefficientTerm2738,coefficientTerm2739, ...
    coefficientTerm2740]=dagBlock09(coefficientTerm2465,coefficientTerm2467,coefficientTerm2466,coefficientTerm2468,coefficientTerm1494,rotation33, ...
    coefficientTerm1528,coefficientTerm2464,coefficientTerm2463,coefficientTerm1393,coefficientTerm1628,coefficientTerm1745, ...
    coefficientTerm1746,coefficientTerm1709,coefficientTerm1711,coefficientTerm1397,coefficientTerm1636,coefficientTerm1747, ...
    coefficientTerm1748,coefficientTerm1725,coefficientTerm1727,coefficientTerm1401,coefficientTerm1644,coefficientTerm1749, ...
    coefficientTerm1750,coefficientTerm1741,coefficientTerm1743,coefficientTerm1421,coefficientTerm1478,coefficientTerm1526, ...
    coefficientTerm1433,coefficientTerm1425,coefficientTerm1486,coefficientTerm1527,coefficientTerm1437,coefficientTerm1429, ...
    coefficientTerm1441,massLength,coefficientTerm2449,coefficientTerm2451,totalMass,coefficientTerm2429, ...
    cableX,cableY,coefficientTerm2353,coefficientTerm2354,coefficientTerm2355,coefficientTerm2356, ...
    coefficientTerm2357,coefficientTerm2257,coefficientTerm2258,coefficientTerm2219,coefficientTerm2220,coefficientTerm1365, ...
    coefficientTerm1363,coefficientTerm1362,coefficientTerm1364,coefficientTerm1208,coefficientTerm1204,coefficientTerm1140, ...
    coefficientTerm1143,coefficientTerm1377,coefficientTerm1375,coefficientTerm1374,coefficientTerm1376,coefficientTerm1226, ...
    coefficientTerm1222,coefficientTerm1164,coefficientTerm1167,cableZ,coefficientTerm1389,coefficientTerm1387, ...
    coefficientTerm1386,coefficientTerm1388,coefficientTerm1244,coefficientTerm1240,coefficientTerm1188,coefficientTerm1191, ...
    coefficientTerm0666,coefficientTerm0664,coefficientTerm0663,coefficientTerm0665,coefficientTerm0678,coefficientTerm0676, ...
    coefficientTerm0675,coefficientTerm0677,coefficientTerm0690,coefficientTerm0688,coefficientTerm0687,coefficientTerm0689, ...
    coefficientTerm0332,coefficientTerm0396,coefficientTerm0334,coefficientTerm0347,coefficientTerm0399,coefficientTerm0349)
coefficientTerm2469=coefficientTerm2465+coefficientTerm2467;
coefficientTerm2470=coefficientTerm2466+coefficientTerm2468;
coefficientTerm2471=coefficientTerm1494*rotation33;
coefficientTerm2472=coefficientTerm1528*rotation33;
coefficientTerm2473=coefficientTerm2469+coefficientTerm2471;
coefficientTerm2474=coefficientTerm2470+coefficientTerm2472;
coefficientTerm2475=coefficientTerm2464+coefficientTerm2473;
coefficientTerm2476=coefficientTerm2463+coefficientTerm2474;
coefficientTerm2477=coefficientTerm1393*coefficientTerm1628;
coefficientTerm2478=coefficientTerm1393*coefficientTerm1745;
coefficientTerm2479=coefficientTerm1393*coefficientTerm1746;
coefficientTerm2480=coefficientTerm1393*coefficientTerm1709;
coefficientTerm2481=coefficientTerm1393*coefficientTerm1711;
coefficientTerm2482=coefficientTerm1397*coefficientTerm1636;
coefficientTerm2483=coefficientTerm1397*coefficientTerm1747;
coefficientTerm2484=coefficientTerm1397*coefficientTerm1748;
coefficientTerm2485=coefficientTerm1397*coefficientTerm1725;
coefficientTerm2486=coefficientTerm1397*coefficientTerm1727;
coefficientTerm2487=coefficientTerm2477+coefficientTerm2482;
coefficientTerm2488=coefficientTerm2478+coefficientTerm2483;
coefficientTerm2489=coefficientTerm2479+coefficientTerm2484;
coefficientTerm2490=coefficientTerm2480+coefficientTerm2485;
coefficientTerm2491=coefficientTerm2481+coefficientTerm2486;
coefficientTerm2492=coefficientTerm1401*coefficientTerm1644;
coefficientTerm2493=coefficientTerm1401*coefficientTerm1749;
coefficientTerm2494=coefficientTerm1401*coefficientTerm1750;
coefficientTerm2495=coefficientTerm1401*coefficientTerm1741;
coefficientTerm2496=coefficientTerm1401*coefficientTerm1743;
coefficientTerm2497=coefficientTerm2487+coefficientTerm2492;
coefficientTerm2498=coefficientTerm2488+coefficientTerm2493;
coefficientTerm2499=coefficientTerm2489+coefficientTerm2494;
coefficientTerm2500=coefficientTerm2490+coefficientTerm2495;
coefficientTerm2501=coefficientTerm2491+coefficientTerm2496;
coefficientTerm2502=coefficientTerm1421*coefficientTerm1478;
coefficientTerm2503=coefficientTerm1421*coefficientTerm1526;
coefficientTerm2504=coefficientTerm1433*coefficientTerm1478;
coefficientTerm2505=coefficientTerm2503+coefficientTerm2504;
coefficientTerm2506=coefficientTerm1433*coefficientTerm1526;
coefficientTerm2507=coefficientTerm1425*coefficientTerm1486;
coefficientTerm2508=coefficientTerm1425*coefficientTerm1527;
coefficientTerm2509=coefficientTerm1437*coefficientTerm1486;
coefficientTerm2510=coefficientTerm2508+coefficientTerm2509;
coefficientTerm2511=coefficientTerm1437*coefficientTerm1527;
coefficientTerm2512=coefficientTerm2502+coefficientTerm2507;
coefficientTerm2513=coefficientTerm2505+coefficientTerm2510;
coefficientTerm2514=coefficientTerm2506+coefficientTerm2511;
coefficientTerm2515=coefficientTerm1429*coefficientTerm1494;
coefficientTerm2516=coefficientTerm1429*coefficientTerm1528;
coefficientTerm2517=coefficientTerm1441*coefficientTerm1494;
coefficientTerm2518=coefficientTerm2516+coefficientTerm2517;
coefficientTerm2519=coefficientTerm1441*coefficientTerm1528;
coefficientTerm2520=coefficientTerm2512+coefficientTerm2515;
coefficientTerm2521=coefficientTerm2513+coefficientTerm2518;
coefficientTerm2522=coefficientTerm2514+coefficientTerm2519;
coefficientTerm2523=coefficientTerm2520*3;
coefficientTerm2524=coefficientTerm2521*3;
coefficientTerm2525=coefficientTerm2522*3;
coefficientTerm2526=coefficientTerm2497+coefficientTerm2523;
coefficientTerm2527=coefficientTerm2498+coefficientTerm2524;
coefficientTerm2528=coefficientTerm2499+coefficientTerm2525;
coefficientTerm2529=coefficientTerm2523+coefficientTerm2526;
coefficientTerm2530=coefficientTerm2524+coefficientTerm2527;
coefficientTerm2531=coefficientTerm2525+coefficientTerm2528;
coefficientTerm2532=coefficientTerm2497+coefficientTerm2529;
coefficientTerm2533=coefficientTerm2498+coefficientTerm2530;
coefficientTerm2534=coefficientTerm2499+coefficientTerm2531;
coefficientTerm2535=coefficientTerm2500+coefficientTerm2500;
coefficientTerm2536=coefficientTerm2501+coefficientTerm2501;
coefficientTerm2537=coefficientTerm2532*massLength;
coefficientTerm2538=coefficientTerm2533*massLength;
coefficientTerm2539=coefficientTerm2534*massLength;
coefficientTerm2540=coefficientTerm2535*massLength;
coefficientTerm2541=coefficientTerm2536*massLength;
coefficientTerm2542=coefficientTerm2537*(-1);
coefficientTerm2543=coefficientTerm2538*(-1);
coefficientTerm2544=coefficientTerm2539*(-1);
coefficientTerm2545=coefficientTerm2540*(-1);
coefficientTerm2546=coefficientTerm2541*(-1);
coefficientTerm2547=coefficientTerm2475+coefficientTerm2543;
coefficientTerm2548=coefficientTerm2476+coefficientTerm2544;
coefficientTerm2549=coefficientTerm2449+coefficientTerm2545;
coefficientTerm2550=coefficientTerm2451+coefficientTerm2546;
coefficientTerm2551=coefficientTerm2550/totalMass;
coefficientTerm2552=coefficientTerm2547/totalMass;
coefficientTerm2553=coefficientTerm2429/totalMass;
coefficientTerm2554=coefficientTerm2549/totalMass;
coefficientTerm2555=coefficientTerm2548/totalMass;
coefficientTerm2556=coefficientTerm2542/totalMass;
coefficientTerm2557=cableX*coefficientTerm2551;
coefficientTerm2558=cableX*coefficientTerm2552;
coefficientTerm2559=cableX*coefficientTerm2553;
coefficientTerm2560=cableX*coefficientTerm2554;
coefficientTerm2561=cableX*coefficientTerm2555;
coefficientTerm2562=cableX*coefficientTerm2556;
coefficientTerm2563=cableY*coefficientTerm2551;
coefficientTerm2564=cableY*coefficientTerm2552;
coefficientTerm2565=cableY*coefficientTerm2553;
coefficientTerm2566=cableY*coefficientTerm2554;
coefficientTerm2567=cableY*coefficientTerm2555;
coefficientTerm2568=cableY*coefficientTerm2556;
coefficientTerm2575=coefficientTerm2353*3;
coefficientTerm2576=coefficientTerm2354*3;
coefficientTerm2577=coefficientTerm2355*3;
coefficientTerm2578=coefficientTerm2356*3;
coefficientTerm2579=coefficientTerm2357*3;
coefficientTerm2580=coefficientTerm1393*coefficientTerm2575;
coefficientTerm2581=coefficientTerm1393*coefficientTerm2576;
coefficientTerm2582=coefficientTerm1393*coefficientTerm2577;
coefficientTerm2583=coefficientTerm1393*coefficientTerm2578;
coefficientTerm2584=coefficientTerm1393*coefficientTerm2579;
coefficientTerm2585=coefficientTerm1397*coefficientTerm2575;
coefficientTerm2586=coefficientTerm1397*coefficientTerm2576;
coefficientTerm2587=coefficientTerm1397*coefficientTerm2577;
coefficientTerm2588=coefficientTerm1397*coefficientTerm2578;
coefficientTerm2589=coefficientTerm1397*coefficientTerm2579;
coefficientTerm2595=coefficientTerm2560+coefficientTerm2580;
coefficientTerm2596=coefficientTerm2558+coefficientTerm2581;
coefficientTerm2597=coefficientTerm2557+coefficientTerm2582;
coefficientTerm2598=coefficientTerm2561+coefficientTerm2583;
coefficientTerm2599=coefficientTerm2562+coefficientTerm2584;
coefficientTerm2600=coefficientTerm2566+coefficientTerm2585;
coefficientTerm2601=coefficientTerm2564+coefficientTerm2586;
coefficientTerm2602=coefficientTerm2563+coefficientTerm2587;
coefficientTerm2603=coefficientTerm2567+coefficientTerm2588;
coefficientTerm2604=coefficientTerm2568+coefficientTerm2589;
coefficientTerm2610=coefficientTerm2257*3;
coefficientTerm2611=coefficientTerm2258*3;
coefficientTerm2612=coefficientTerm1421*coefficientTerm2610;
coefficientTerm2613=coefficientTerm1421*coefficientTerm2611;
coefficientTerm2614=coefficientTerm1433*coefficientTerm2610;
coefficientTerm2615=coefficientTerm1433*coefficientTerm2611;
coefficientTerm2616=coefficientTerm2612+coefficientTerm2615;
coefficientTerm2617=coefficientTerm1425*coefficientTerm2610;
coefficientTerm2618=coefficientTerm1425*coefficientTerm2611;
coefficientTerm2619=coefficientTerm1437*coefficientTerm2610;
coefficientTerm2620=coefficientTerm1437*coefficientTerm2611;
coefficientTerm2621=coefficientTerm2617+coefficientTerm2620;
coefficientTerm2627=coefficientTerm2596+coefficientTerm2616;
coefficientTerm2628=coefficientTerm2599+coefficientTerm2613;
coefficientTerm2629=coefficientTerm2598+coefficientTerm2614;
coefficientTerm2630=coefficientTerm2601+coefficientTerm2621;
coefficientTerm2631=coefficientTerm2604+coefficientTerm2618;
coefficientTerm2632=coefficientTerm2603+coefficientTerm2619;
coefficientTerm2636=coefficientTerm1478*coefficientTerm2219;
coefficientTerm2637=coefficientTerm1478*coefficientTerm2220;
coefficientTerm2638=coefficientTerm1526*coefficientTerm2219;
coefficientTerm2639=coefficientTerm1526*coefficientTerm2220;
coefficientTerm2640=coefficientTerm2636+coefficientTerm2639;
coefficientTerm2641=coefficientTerm1486*coefficientTerm2219;
coefficientTerm2642=coefficientTerm1486*coefficientTerm2220;
coefficientTerm2643=coefficientTerm1527*coefficientTerm2219;
coefficientTerm2644=coefficientTerm1527*coefficientTerm2220;
coefficientTerm2645=coefficientTerm2641+coefficientTerm2644;
coefficientTerm2651=coefficientTerm2627+coefficientTerm2640;
coefficientTerm2652=coefficientTerm2628+coefficientTerm2637;
coefficientTerm2653=coefficientTerm2629+coefficientTerm2638;
coefficientTerm2654=coefficientTerm2630+coefficientTerm2645;
coefficientTerm2655=coefficientTerm2631+coefficientTerm2642;
coefficientTerm2656=coefficientTerm2632+coefficientTerm2643;
coefficientTerm2660=cableX*coefficientTerm1365;
coefficientTerm2661=cableX*coefficientTerm1363;
coefficientTerm2662=cableX*coefficientTerm1362;
coefficientTerm2663=cableX*coefficientTerm1364;
coefficientTerm2664=cableX*coefficientTerm1208;
coefficientTerm2665=cableX*coefficientTerm1204;
coefficientTerm2666=cableX*coefficientTerm1140;
coefficientTerm2667=cableX*coefficientTerm1143;
coefficientTerm2668=cableY*coefficientTerm1377;
coefficientTerm2669=cableY*coefficientTerm1375;
coefficientTerm2670=cableY*coefficientTerm1374;
coefficientTerm2671=cableY*coefficientTerm1376;
coefficientTerm2672=cableY*coefficientTerm1226;
coefficientTerm2673=cableY*coefficientTerm1222;
coefficientTerm2674=cableY*coefficientTerm1164;
coefficientTerm2675=cableY*coefficientTerm1167;
coefficientTerm2676=coefficientTerm2660+coefficientTerm2668;
coefficientTerm2677=coefficientTerm2661+coefficientTerm2669;
coefficientTerm2678=coefficientTerm2662+coefficientTerm2670;
coefficientTerm2679=coefficientTerm2663+coefficientTerm2671;
coefficientTerm2680=coefficientTerm2664+coefficientTerm2672;
coefficientTerm2681=coefficientTerm2665+coefficientTerm2673;
coefficientTerm2682=coefficientTerm2666+coefficientTerm2674;
coefficientTerm2683=coefficientTerm2667+coefficientTerm2675;
coefficientTerm2684=cableZ*coefficientTerm1389;
coefficientTerm2685=cableZ*coefficientTerm1387;
coefficientTerm2686=cableZ*coefficientTerm1386;
coefficientTerm2687=cableZ*coefficientTerm1388;
coefficientTerm2688=cableZ*coefficientTerm1244;
coefficientTerm2689=cableZ*coefficientTerm1240;
coefficientTerm2690=cableZ*coefficientTerm1188;
coefficientTerm2691=cableZ*coefficientTerm1191;
coefficientTerm2692=coefficientTerm2676+coefficientTerm2684;
coefficientTerm2693=coefficientTerm2677+coefficientTerm2685;
coefficientTerm2694=coefficientTerm2678+coefficientTerm2686;
coefficientTerm2695=coefficientTerm2679+coefficientTerm2687;
coefficientTerm2696=coefficientTerm2680+coefficientTerm2688;
coefficientTerm2697=coefficientTerm2681+coefficientTerm2689;
coefficientTerm2698=coefficientTerm2682+coefficientTerm2690;
coefficientTerm2699=coefficientTerm2683+coefficientTerm2691;
coefficientTerm2700=coefficientTerm0666*coefficientTerm1393;
coefficientTerm2701=coefficientTerm0664*coefficientTerm1393;
coefficientTerm2702=coefficientTerm0663*coefficientTerm1393;
coefficientTerm2703=coefficientTerm0665*coefficientTerm1393;
coefficientTerm2704=coefficientTerm0678*coefficientTerm1397;
coefficientTerm2705=coefficientTerm0676*coefficientTerm1397;
coefficientTerm2706=coefficientTerm0675*coefficientTerm1397;
coefficientTerm2707=coefficientTerm0677*coefficientTerm1397;
coefficientTerm2708=coefficientTerm2700+coefficientTerm2704;
coefficientTerm2709=coefficientTerm2701+coefficientTerm2705;
coefficientTerm2710=coefficientTerm2702+coefficientTerm2706;
coefficientTerm2711=coefficientTerm2703+coefficientTerm2707;
coefficientTerm2712=coefficientTerm0690*coefficientTerm1401;
coefficientTerm2713=coefficientTerm0688*coefficientTerm1401;
coefficientTerm2714=coefficientTerm0687*coefficientTerm1401;
coefficientTerm2715=coefficientTerm0689*coefficientTerm1401;
coefficientTerm2716=coefficientTerm2708+coefficientTerm2712;
coefficientTerm2717=coefficientTerm2709+coefficientTerm2713;
coefficientTerm2718=coefficientTerm2710+coefficientTerm2714;
coefficientTerm2719=coefficientTerm2711+coefficientTerm2715;
coefficientTerm2720=coefficientTerm2716*4;
coefficientTerm2721=coefficientTerm2717*4;
coefficientTerm2722=coefficientTerm2718*4;
coefficientTerm2723=coefficientTerm2719*4;
coefficientTerm2724=coefficientTerm2695+coefficientTerm2720;
coefficientTerm2725=coefficientTerm2693+coefficientTerm2721;
coefficientTerm2726=coefficientTerm2692+coefficientTerm2722;
coefficientTerm2727=coefficientTerm2694+coefficientTerm2723;
coefficientTerm2728=coefficientTerm0332*coefficientTerm1421;
coefficientTerm2729=coefficientTerm0396*coefficientTerm1421;
coefficientTerm2730=coefficientTerm0334*coefficientTerm1421;
coefficientTerm2731=coefficientTerm0332*coefficientTerm1433;
coefficientTerm2732=coefficientTerm0396*coefficientTerm1433;
coefficientTerm2733=coefficientTerm0334*coefficientTerm1433;
coefficientTerm2734=coefficientTerm0347*coefficientTerm1425;
coefficientTerm2735=coefficientTerm0399*coefficientTerm1425;
coefficientTerm2736=coefficientTerm0349*coefficientTerm1425;
coefficientTerm2737=coefficientTerm0347*coefficientTerm1437;
coefficientTerm2738=coefficientTerm0399*coefficientTerm1437;
coefficientTerm2739=coefficientTerm0349*coefficientTerm1437;
coefficientTerm2740=coefficientTerm2728+coefficientTerm2734;
end

function [coefficientTerm2952,coefficientTerm2969,coefficientTerm2970,coefficientTerm2971,coefficientTerm2972,coefficientTerm2973, ...
    coefficientTerm2974,coefficientTerm2975,coefficientTerm2976,coefficientTerm2977,coefficientTerm2978,coefficientTerm2979, ...
    coefficientTerm2980]=dagBlock10(coefficientTerm2729,coefficientTerm2735,coefficientTerm2730,coefficientTerm2736,coefficientTerm2731,coefficientTerm2737, ...
    coefficientTerm2732,coefficientTerm2738,coefficientTerm2733,coefficientTerm2739,coefficientTerm0362,coefficientTerm1429, ...
    coefficientTerm0402,coefficientTerm0364,coefficientTerm1441,coefficientTerm2740,coefficientTerm2727,coefficientTerm2725, ...
    coefficientTerm2724,coefficientTerm0297,coefficientTerm1478,coefficientTerm1526,coefficientTerm0306,coefficientTerm1486, ...
    coefficientTerm1527,coefficientTerm0315,coefficientTerm1494,coefficientTerm1528,coefficientTerm1628,rotation13, ...
    coefficientTerm1745,coefficientTerm1746,coefficientTerm1709,coefficientTerm1711,coefficientTerm1636,rotation23, ...
    coefficientTerm1747,coefficientTerm1748,coefficientTerm1725,coefficientTerm1727,coefficientTerm1644,rotation33, ...
    coefficientTerm1749,coefficientTerm1750,coefficientTerm1741,coefficientTerm1743,coefficientTerm1393,coefficientTerm1946, ...
    coefficientTerm2196,coefficientTerm2198,coefficientTerm2197,coefficientTerm2195,coefficientTerm2152,coefficientTerm1397, ...
    coefficientTerm1966,coefficientTerm2200,coefficientTerm2202,coefficientTerm2201,coefficientTerm2199,coefficientTerm2172, ...
    coefficientTerm1401,coefficientTerm1986,coefficientTerm2204,coefficientTerm2206,coefficientTerm2205,coefficientTerm2203, ...
    coefficientTerm2192,coefficientTerm1421,coefficientTerm1433,coefficientTerm1425,coefficientTerm1437,massLength, ...
    coefficientTerm2726,totalMass,coefficientTerm2696,coefficientTerm2697,coefficientTerm2698,coefficientTerm2699)
coefficientTerm2741=coefficientTerm2729+coefficientTerm2735;
coefficientTerm2742=coefficientTerm2730+coefficientTerm2736;
coefficientTerm2743=coefficientTerm2731+coefficientTerm2737;
coefficientTerm2744=coefficientTerm2732+coefficientTerm2738;
coefficientTerm2745=coefficientTerm2733+coefficientTerm2739;
coefficientTerm2746=coefficientTerm0362*coefficientTerm1429;
coefficientTerm2747=coefficientTerm0402*coefficientTerm1429;
coefficientTerm2748=coefficientTerm0364*coefficientTerm1429;
coefficientTerm2749=coefficientTerm0362*coefficientTerm1441;
coefficientTerm2750=coefficientTerm0402*coefficientTerm1441;
coefficientTerm2751=coefficientTerm0364*coefficientTerm1441;
coefficientTerm2752=coefficientTerm2740+coefficientTerm2746;
coefficientTerm2753=coefficientTerm2741+coefficientTerm2747;
coefficientTerm2754=coefficientTerm2742+coefficientTerm2748;
coefficientTerm2755=coefficientTerm2743+coefficientTerm2749;
coefficientTerm2756=coefficientTerm2744+coefficientTerm2750;
coefficientTerm2757=coefficientTerm2745+coefficientTerm2751;
coefficientTerm2758=coefficientTerm2752*6;
coefficientTerm2759=coefficientTerm2753*6;
coefficientTerm2760=coefficientTerm2754*6;
coefficientTerm2761=coefficientTerm2755*6;
coefficientTerm2762=coefficientTerm2756*6;
coefficientTerm2763=coefficientTerm2757*6;
coefficientTerm2764=coefficientTerm2727+coefficientTerm2758;
coefficientTerm2765=coefficientTerm2725+coefficientTerm2759;
coefficientTerm2766=coefficientTerm2724+coefficientTerm2760;
coefficientTerm2767=coefficientTerm0297*coefficientTerm1478;
coefficientTerm2768=coefficientTerm0297*coefficientTerm1526;
coefficientTerm2769=coefficientTerm0306*coefficientTerm1486;
coefficientTerm2770=coefficientTerm0306*coefficientTerm1527;
coefficientTerm2771=coefficientTerm2767+coefficientTerm2769;
coefficientTerm2772=coefficientTerm2768+coefficientTerm2770;
coefficientTerm2773=coefficientTerm0315*coefficientTerm1494;
coefficientTerm2774=coefficientTerm0315*coefficientTerm1528;
coefficientTerm2775=coefficientTerm2771+coefficientTerm2773;
coefficientTerm2776=coefficientTerm2772+coefficientTerm2774;
coefficientTerm2777=coefficientTerm2775*4;
coefficientTerm2778=coefficientTerm2776*4;
coefficientTerm2779=coefficientTerm2765+coefficientTerm2777;
coefficientTerm2780=coefficientTerm2762+coefficientTerm2778;
coefficientTerm2781=coefficientTerm1628*rotation13;
coefficientTerm2782=coefficientTerm1745*rotation13;
coefficientTerm2783=coefficientTerm1746*rotation13;
coefficientTerm2784=coefficientTerm1709*rotation13;
coefficientTerm2785=coefficientTerm1711*rotation13;
coefficientTerm2786=coefficientTerm1636*rotation23;
coefficientTerm2787=coefficientTerm1747*rotation23;
coefficientTerm2788=coefficientTerm1748*rotation23;
coefficientTerm2789=coefficientTerm1725*rotation23;
coefficientTerm2790=coefficientTerm1727*rotation23;
coefficientTerm2791=coefficientTerm2781+coefficientTerm2786;
coefficientTerm2792=coefficientTerm2782+coefficientTerm2787;
coefficientTerm2793=coefficientTerm2783+coefficientTerm2788;
coefficientTerm2794=coefficientTerm2784+coefficientTerm2789;
coefficientTerm2795=coefficientTerm2785+coefficientTerm2790;
coefficientTerm2796=coefficientTerm1644*rotation33;
coefficientTerm2797=coefficientTerm1749*rotation33;
coefficientTerm2798=coefficientTerm1750*rotation33;
coefficientTerm2799=coefficientTerm1741*rotation33;
coefficientTerm2800=coefficientTerm1743*rotation33;
coefficientTerm2801=coefficientTerm2791+coefficientTerm2796;
coefficientTerm2802=coefficientTerm2792+coefficientTerm2797;
coefficientTerm2803=coefficientTerm2793+coefficientTerm2798;
coefficientTerm2804=coefficientTerm2794+coefficientTerm2799;
coefficientTerm2805=coefficientTerm2795+coefficientTerm2800;
coefficientTerm2806=coefficientTerm2779+coefficientTerm2801;
coefficientTerm2807=coefficientTerm2780+coefficientTerm2802;
coefficientTerm2808=coefficientTerm2761+coefficientTerm2804;
coefficientTerm2809=coefficientTerm2763+coefficientTerm2805;
coefficientTerm2810=coefficientTerm1393*coefficientTerm1946;
coefficientTerm2811=coefficientTerm1393*coefficientTerm2196;
coefficientTerm2812=coefficientTerm1393*coefficientTerm2198;
coefficientTerm2813=coefficientTerm1393*coefficientTerm2197;
coefficientTerm2814=coefficientTerm1393*coefficientTerm2195;
coefficientTerm2815=coefficientTerm1393*coefficientTerm2152;
coefficientTerm2816=coefficientTerm1397*coefficientTerm1966;
coefficientTerm2817=coefficientTerm1397*coefficientTerm2200;
coefficientTerm2818=coefficientTerm1397*coefficientTerm2202;
coefficientTerm2819=coefficientTerm1397*coefficientTerm2201;
coefficientTerm2820=coefficientTerm1397*coefficientTerm2199;
coefficientTerm2821=coefficientTerm1397*coefficientTerm2172;
coefficientTerm2822=coefficientTerm2810+coefficientTerm2816;
coefficientTerm2823=coefficientTerm2811+coefficientTerm2817;
coefficientTerm2824=coefficientTerm2812+coefficientTerm2818;
coefficientTerm2825=coefficientTerm2813+coefficientTerm2819;
coefficientTerm2826=coefficientTerm2814+coefficientTerm2820;
coefficientTerm2827=coefficientTerm2815+coefficientTerm2821;
coefficientTerm2828=coefficientTerm1401*coefficientTerm1986;
coefficientTerm2829=coefficientTerm1401*coefficientTerm2204;
coefficientTerm2830=coefficientTerm1401*coefficientTerm2206;
coefficientTerm2831=coefficientTerm1401*coefficientTerm2205;
coefficientTerm2832=coefficientTerm1401*coefficientTerm2203;
coefficientTerm2833=coefficientTerm1401*coefficientTerm2192;
coefficientTerm2834=coefficientTerm2822+coefficientTerm2828;
coefficientTerm2835=coefficientTerm2823+coefficientTerm2829;
coefficientTerm2836=coefficientTerm2824+coefficientTerm2830;
coefficientTerm2837=coefficientTerm2825+coefficientTerm2831;
coefficientTerm2838=coefficientTerm2826+coefficientTerm2832;
coefficientTerm2839=coefficientTerm2827+coefficientTerm2833;
coefficientTerm2840=coefficientTerm1421*coefficientTerm1628;
coefficientTerm2841=coefficientTerm1421*coefficientTerm1745;
coefficientTerm2842=coefficientTerm1421*coefficientTerm1746;
coefficientTerm2843=coefficientTerm1421*coefficientTerm1709;
coefficientTerm2844=coefficientTerm1421*coefficientTerm1711;
coefficientTerm2845=coefficientTerm1433*coefficientTerm1628;
coefficientTerm2846=coefficientTerm2841+coefficientTerm2845;
coefficientTerm2847=coefficientTerm1433*coefficientTerm1745;
coefficientTerm2848=coefficientTerm2842+coefficientTerm2847;
coefficientTerm2849=coefficientTerm1433*coefficientTerm1746;
coefficientTerm2850=coefficientTerm1433*coefficientTerm1709;
coefficientTerm2851=coefficientTerm1433*coefficientTerm1711;
coefficientTerm2852=coefficientTerm1425*coefficientTerm1636;
coefficientTerm2853=coefficientTerm1425*coefficientTerm1747;
coefficientTerm2854=coefficientTerm1425*coefficientTerm1748;
coefficientTerm2855=coefficientTerm1425*coefficientTerm1725;
coefficientTerm2856=coefficientTerm1425*coefficientTerm1727;
coefficientTerm2857=coefficientTerm1437*coefficientTerm1636;
coefficientTerm2858=coefficientTerm2853+coefficientTerm2857;
coefficientTerm2859=coefficientTerm1437*coefficientTerm1747;
coefficientTerm2860=coefficientTerm2854+coefficientTerm2859;
coefficientTerm2861=coefficientTerm1437*coefficientTerm1748;
coefficientTerm2862=coefficientTerm1437*coefficientTerm1725;
coefficientTerm2863=coefficientTerm1437*coefficientTerm1727;
coefficientTerm2864=coefficientTerm2840+coefficientTerm2852;
coefficientTerm2865=coefficientTerm2846+coefficientTerm2858;
coefficientTerm2866=coefficientTerm2848+coefficientTerm2860;
coefficientTerm2867=coefficientTerm2843+coefficientTerm2855;
coefficientTerm2868=coefficientTerm2844+coefficientTerm2856;
coefficientTerm2869=coefficientTerm2849+coefficientTerm2861;
coefficientTerm2870=coefficientTerm2850+coefficientTerm2862;
coefficientTerm2871=coefficientTerm2851+coefficientTerm2863;
coefficientTerm2872=coefficientTerm1429*coefficientTerm1644;
coefficientTerm2873=coefficientTerm1429*coefficientTerm1749;
coefficientTerm2874=coefficientTerm1429*coefficientTerm1750;
coefficientTerm2875=coefficientTerm1429*coefficientTerm1741;
coefficientTerm2876=coefficientTerm1429*coefficientTerm1743;
coefficientTerm2877=coefficientTerm1441*coefficientTerm1644;
coefficientTerm2878=coefficientTerm2873+coefficientTerm2877;
coefficientTerm2879=coefficientTerm1441*coefficientTerm1749;
coefficientTerm2880=coefficientTerm2874+coefficientTerm2879;
coefficientTerm2881=coefficientTerm1441*coefficientTerm1750;
coefficientTerm2882=coefficientTerm1441*coefficientTerm1741;
coefficientTerm2883=coefficientTerm1441*coefficientTerm1743;
coefficientTerm2884=coefficientTerm2864+coefficientTerm2872;
coefficientTerm2885=coefficientTerm2865+coefficientTerm2878;
coefficientTerm2886=coefficientTerm2866+coefficientTerm2880;
coefficientTerm2887=coefficientTerm2867+coefficientTerm2875;
coefficientTerm2888=coefficientTerm2868+coefficientTerm2876;
coefficientTerm2889=coefficientTerm2869+coefficientTerm2881;
coefficientTerm2890=coefficientTerm2870+coefficientTerm2882;
coefficientTerm2891=coefficientTerm2871+coefficientTerm2883;
coefficientTerm2892=coefficientTerm2884*4;
coefficientTerm2893=coefficientTerm2885*4;
coefficientTerm2894=coefficientTerm2886*4;
coefficientTerm2895=coefficientTerm2887*4;
coefficientTerm2896=coefficientTerm2888*4;
coefficientTerm2897=coefficientTerm2889*4;
coefficientTerm2898=coefficientTerm2890*4;
coefficientTerm2899=coefficientTerm2891*4;
coefficientTerm2900=coefficientTerm2834+coefficientTerm2892;
coefficientTerm2901=coefficientTerm2835+coefficientTerm2893;
coefficientTerm2902=coefficientTerm2836+coefficientTerm2894;
coefficientTerm2903=coefficientTerm2837+coefficientTerm2895;
coefficientTerm2904=coefficientTerm2838+coefficientTerm2896;
coefficientTerm2905=coefficientTerm1478*coefficientTerm1478;
coefficientTerm2906=coefficientTerm1478*coefficientTerm1526;
coefficientTerm2907=coefficientTerm2906+coefficientTerm2906;
coefficientTerm2908=coefficientTerm1526*coefficientTerm1526;
coefficientTerm2909=coefficientTerm1486*coefficientTerm1486;
coefficientTerm2910=coefficientTerm1486*coefficientTerm1527;
coefficientTerm2911=coefficientTerm2910+coefficientTerm2910;
coefficientTerm2912=coefficientTerm1527*coefficientTerm1527;
coefficientTerm2913=coefficientTerm2905+coefficientTerm2909;
coefficientTerm2914=coefficientTerm2907+coefficientTerm2911;
coefficientTerm2915=coefficientTerm2908+coefficientTerm2912;
coefficientTerm2916=coefficientTerm1494*coefficientTerm1494;
coefficientTerm2917=coefficientTerm1494*coefficientTerm1528;
coefficientTerm2918=coefficientTerm2917+coefficientTerm2917;
coefficientTerm2919=coefficientTerm1528*coefficientTerm1528;
coefficientTerm2920=coefficientTerm2913+coefficientTerm2916;
coefficientTerm2921=coefficientTerm2914+coefficientTerm2918;
coefficientTerm2922=coefficientTerm2915+coefficientTerm2919;
coefficientTerm2923=coefficientTerm2920*6;
coefficientTerm2924=coefficientTerm2921*6;
coefficientTerm2925=coefficientTerm2922*6;
coefficientTerm2926=coefficientTerm2900+coefficientTerm2923;
coefficientTerm2927=coefficientTerm2901+coefficientTerm2924;
coefficientTerm2928=coefficientTerm2902+coefficientTerm2925;
coefficientTerm2929=coefficientTerm2892+coefficientTerm2926;
coefficientTerm2930=coefficientTerm2893+coefficientTerm2927;
coefficientTerm2931=coefficientTerm2894+coefficientTerm2928;
coefficientTerm2932=coefficientTerm2897+coefficientTerm2897;
coefficientTerm2933=coefficientTerm2895+coefficientTerm2903;
coefficientTerm2934=coefficientTerm2898+coefficientTerm2898;
coefficientTerm2935=coefficientTerm2896+coefficientTerm2904;
coefficientTerm2936=coefficientTerm2899+coefficientTerm2899;
coefficientTerm2937=coefficientTerm2834+coefficientTerm2929;
coefficientTerm2938=coefficientTerm2835+coefficientTerm2930;
coefficientTerm2939=coefficientTerm2836+coefficientTerm2931;
coefficientTerm2940=coefficientTerm2837+coefficientTerm2933;
coefficientTerm2941=coefficientTerm2838+coefficientTerm2935;
coefficientTerm2942=coefficientTerm2839+coefficientTerm2839;
coefficientTerm2943=coefficientTerm2937*massLength;
coefficientTerm2944=coefficientTerm2938*massLength;
coefficientTerm2945=coefficientTerm2939*massLength;
coefficientTerm2946=coefficientTerm2940*massLength;
coefficientTerm2947=coefficientTerm2941*massLength;
coefficientTerm2948=coefficientTerm2942*massLength;
coefficientTerm2949=coefficientTerm2932*massLength;
coefficientTerm2950=coefficientTerm2934*massLength;
coefficientTerm2951=coefficientTerm2936*massLength;
coefficientTerm2952=coefficientTerm2943*(-1);
coefficientTerm2953=coefficientTerm2944*(-1);
coefficientTerm2954=coefficientTerm2945*(-1);
coefficientTerm2955=coefficientTerm2946*(-1);
coefficientTerm2956=coefficientTerm2947*(-1);
coefficientTerm2957=coefficientTerm2948*(-1);
coefficientTerm2958=coefficientTerm2949*(-1);
coefficientTerm2959=coefficientTerm2950*(-1);
coefficientTerm2960=coefficientTerm2951*(-1);
coefficientTerm2961=coefficientTerm2806+coefficientTerm2953;
coefficientTerm2962=coefficientTerm2807+coefficientTerm2954;
coefficientTerm2963=coefficientTerm2764+coefficientTerm2955;
coefficientTerm2964=coefficientTerm2766+coefficientTerm2956;
coefficientTerm2965=coefficientTerm2726+coefficientTerm2957;
coefficientTerm2966=coefficientTerm2803+coefficientTerm2958;
coefficientTerm2967=coefficientTerm2808+coefficientTerm2959;
coefficientTerm2968=coefficientTerm2809+coefficientTerm2960;
coefficientTerm2969=coefficientTerm2965/totalMass;
coefficientTerm2970=coefficientTerm2961/totalMass;
coefficientTerm2971=coefficientTerm2963/totalMass;
coefficientTerm2972=coefficientTerm2964/totalMass;
coefficientTerm2973=coefficientTerm2696/totalMass;
coefficientTerm2974=coefficientTerm2697/totalMass;
coefficientTerm2975=coefficientTerm2698/totalMass;
coefficientTerm2976=coefficientTerm2699/totalMass;
coefficientTerm2977=coefficientTerm2967/totalMass;
coefficientTerm2978=coefficientTerm2962/totalMass;
coefficientTerm2979=coefficientTerm2968/totalMass;
coefficientTerm2980=coefficientTerm2966/totalMass;
end

function [coefficientTerm2986,coefficientTerm2987,coefficientTerm2988,coefficientTerm2989,coefficientTerm2999,coefficientTerm3000, ...
    coefficientTerm3001,coefficientTerm3002,coefficientTerm3053,coefficientTerm3193,coefficientTerm3194,coefficientTerm3196, ...
    coefficientTerm3198,coefficientTerm3199,coefficientTerm3200,coefficientTerm3201,coefficientTerm3202,coefficientTerm3203, ...
    coefficientTerm3204,coefficientTerm3205,coefficientTerm3221,coefficientTerm3234,coefficientTerm3236,coefficientTerm3245, ...
    coefficientTerm3247,coefficientTerm3277,coefficientTerm3278,coefficientTerm3279,coefficientTerm3280,coefficientTerm3281, ...
    coefficientTerm3283,coefficientTerm3292,coefficientTerm3293]=dagBlock11(coefficientTerm2952,totalMass,cableX,coefficientTerm2969,coefficientTerm2970,coefficientTerm2971, ...
    coefficientTerm2972,coefficientTerm2973,coefficientTerm2974,coefficientTerm2975,coefficientTerm2976,coefficientTerm2977, ...
    coefficientTerm2978,coefficientTerm2979,coefficientTerm2980,cableY,coefficientTerm2551,coefficientTerm2552, ...
    coefficientTerm2553,coefficientTerm2554,coefficientTerm2555,coefficientTerm2556,coefficientTerm1393,coefficientTerm1397, ...
    coefficientTerm2353,coefficientTerm2354,coefficientTerm2355,coefficientTerm2356,coefficientTerm2357,coefficientTerm1421, ...
    coefficientTerm1433,coefficientTerm1425,coefficientTerm1437,coefficientTerm2257,coefficientTerm2258,coefficientTerm1478, ...
    coefficientTerm1526,coefficientTerm1486,coefficientTerm1527,coefficientTerm1628,coefficientTerm2219,coefficientTerm2220, ...
    coefficientTerm1745,coefficientTerm1746,coefficientTerm1709,coefficientTerm1711,coefficientTerm1636,coefficientTerm1747, ...
    coefficientTerm1748,coefficientTerm1725,coefficientTerm1727,rotation11,rotation21,coefficientTerm0300, ...
    coefficientTerm0291,coefficientTerm0337,coefficientTerm0397,coefficientTerm0339,coefficientTerm0322,coefficientTerm0394, ...
    coefficientTerm0324,verticalReferenceConstant,coefficientTerm2228,horizontalGain1,loadPositionX,horizontalGain2, ...
    loadVelocityX,coefficientTerm2221,horizontalGain3,coefficientTerm2222,coefficientTerm2271,horizontalGain4, ...
    coefficientTerm2272,coefficientTerm2358,horizontalGain5,coefficientTerm2402,coefficientTerm2360,coefficientTerm2404, ...
    coefficientTerm2403,coefficientTerm2597,horizontalGain6,coefficientTerm2651,coefficientTerm2559,coefficientTerm2595, ...
    coefficientTerm2653,coefficientTerm2652,horizontalXReferenceConstant,loadPositionY,loadVelocityY,coefficientTerm2223, ...
    coefficientTerm2224,coefficientTerm2273,coefficientTerm2274)
coefficientTerm2981=coefficientTerm2952/totalMass;
coefficientTerm2982=cableX*coefficientTerm2969;
coefficientTerm2983=cableX*coefficientTerm2970;
coefficientTerm2984=cableX*coefficientTerm2971;
coefficientTerm2985=cableX*coefficientTerm2972;
coefficientTerm2986=cableX*coefficientTerm2973;
coefficientTerm2987=cableX*coefficientTerm2974;
coefficientTerm2988=cableX*coefficientTerm2975;
coefficientTerm2989=cableX*coefficientTerm2976;
coefficientTerm2990=cableX*coefficientTerm2977;
coefficientTerm2991=cableX*coefficientTerm2978;
coefficientTerm2992=cableX*coefficientTerm2979;
coefficientTerm2993=cableX*coefficientTerm2980;
coefficientTerm2994=cableX*coefficientTerm2981;
coefficientTerm2995=cableY*coefficientTerm2969;
coefficientTerm2996=cableY*coefficientTerm2970;
coefficientTerm2997=cableY*coefficientTerm2971;
coefficientTerm2998=cableY*coefficientTerm2972;
coefficientTerm2999=cableY*coefficientTerm2973;
coefficientTerm3000=cableY*coefficientTerm2974;
coefficientTerm3001=cableY*coefficientTerm2975;
coefficientTerm3002=cableY*coefficientTerm2976;
coefficientTerm3003=cableY*coefficientTerm2977;
coefficientTerm3004=cableY*coefficientTerm2978;
coefficientTerm3005=cableY*coefficientTerm2979;
coefficientTerm3006=cableY*coefficientTerm2980;
coefficientTerm3007=cableY*coefficientTerm2981;
coefficientTerm3021=coefficientTerm2551*4;
coefficientTerm3022=coefficientTerm2552*4;
coefficientTerm3023=coefficientTerm2553*4;
coefficientTerm3024=coefficientTerm2554*4;
coefficientTerm3025=coefficientTerm2555*4;
coefficientTerm3026=coefficientTerm2556*4;
coefficientTerm3027=coefficientTerm1393*coefficientTerm3021;
coefficientTerm3028=coefficientTerm1393*coefficientTerm3022;
coefficientTerm3029=coefficientTerm1393*coefficientTerm3023;
coefficientTerm3030=coefficientTerm1393*coefficientTerm3024;
coefficientTerm3031=coefficientTerm1393*coefficientTerm3025;
coefficientTerm3032=coefficientTerm1393*coefficientTerm3026;
coefficientTerm3033=coefficientTerm1397*coefficientTerm3021;
coefficientTerm3034=coefficientTerm1397*coefficientTerm3022;
coefficientTerm3035=coefficientTerm1397*coefficientTerm3023;
coefficientTerm3036=coefficientTerm1397*coefficientTerm3024;
coefficientTerm3037=coefficientTerm1397*coefficientTerm3025;
coefficientTerm3038=coefficientTerm1397*coefficientTerm3026;
coefficientTerm3045=coefficientTerm2985+coefficientTerm3027;
coefficientTerm3046=coefficientTerm2983+coefficientTerm3028;
coefficientTerm3047=coefficientTerm2982+coefficientTerm3029;
coefficientTerm3048=coefficientTerm2984+coefficientTerm3030;
coefficientTerm3049=coefficientTerm2991+coefficientTerm3031;
coefficientTerm3050=coefficientTerm2994+coefficientTerm3032;
coefficientTerm3051=coefficientTerm2998+coefficientTerm3033;
coefficientTerm3052=coefficientTerm2996+coefficientTerm3034;
coefficientTerm3053=coefficientTerm2995+coefficientTerm3035;
coefficientTerm3054=coefficientTerm2997+coefficientTerm3036;
coefficientTerm3055=coefficientTerm3004+coefficientTerm3037;
coefficientTerm3056=coefficientTerm3007+coefficientTerm3038;
coefficientTerm3063=coefficientTerm2353*6;
coefficientTerm3064=coefficientTerm2354*6;
coefficientTerm3065=coefficientTerm2355*6;
coefficientTerm3066=coefficientTerm2356*6;
coefficientTerm3067=coefficientTerm2357*6;
coefficientTerm3068=coefficientTerm1421*coefficientTerm3063;
coefficientTerm3069=coefficientTerm1421*coefficientTerm3064;
coefficientTerm3070=coefficientTerm1421*coefficientTerm3065;
coefficientTerm3071=coefficientTerm1421*coefficientTerm3066;
coefficientTerm3072=coefficientTerm1421*coefficientTerm3067;
coefficientTerm3073=coefficientTerm1433*coefficientTerm3063;
coefficientTerm3074=coefficientTerm1433*coefficientTerm3064;
coefficientTerm3075=coefficientTerm3071+coefficientTerm3074;
coefficientTerm3076=coefficientTerm1433*coefficientTerm3065;
coefficientTerm3077=coefficientTerm1433*coefficientTerm3066;
coefficientTerm3078=coefficientTerm1433*coefficientTerm3067;
coefficientTerm3079=coefficientTerm3069+coefficientTerm3078;
coefficientTerm3080=coefficientTerm1425*coefficientTerm3063;
coefficientTerm3081=coefficientTerm1425*coefficientTerm3064;
coefficientTerm3082=coefficientTerm1425*coefficientTerm3065;
coefficientTerm3083=coefficientTerm1425*coefficientTerm3066;
coefficientTerm3084=coefficientTerm1425*coefficientTerm3067;
coefficientTerm3085=coefficientTerm1437*coefficientTerm3063;
coefficientTerm3086=coefficientTerm1437*coefficientTerm3064;
coefficientTerm3087=coefficientTerm3083+coefficientTerm3086;
coefficientTerm3088=coefficientTerm1437*coefficientTerm3065;
coefficientTerm3089=coefficientTerm1437*coefficientTerm3066;
coefficientTerm3090=coefficientTerm1437*coefficientTerm3067;
coefficientTerm3091=coefficientTerm3081+coefficientTerm3090;
coefficientTerm3104=coefficientTerm3048+coefficientTerm3068;
coefficientTerm3105=coefficientTerm3046+coefficientTerm3079;
coefficientTerm3106=coefficientTerm3045+coefficientTerm3070;
coefficientTerm3107=coefficientTerm3049+coefficientTerm3075;
coefficientTerm3108=coefficientTerm3050+coefficientTerm3072;
coefficientTerm3109=coefficientTerm2990+coefficientTerm3073;
coefficientTerm3110=coefficientTerm2992+coefficientTerm3076;
coefficientTerm3111=coefficientTerm2993+coefficientTerm3077;
coefficientTerm3112=coefficientTerm3054+coefficientTerm3080;
coefficientTerm3113=coefficientTerm3052+coefficientTerm3091;
coefficientTerm3114=coefficientTerm3051+coefficientTerm3082;
coefficientTerm3115=coefficientTerm3055+coefficientTerm3087;
coefficientTerm3116=coefficientTerm3056+coefficientTerm3084;
coefficientTerm3117=coefficientTerm3003+coefficientTerm3085;
coefficientTerm3118=coefficientTerm3005+coefficientTerm3088;
coefficientTerm3119=coefficientTerm3006+coefficientTerm3089;
coefficientTerm3128=coefficientTerm2257*4;
coefficientTerm3129=coefficientTerm2258*4;
coefficientTerm3130=coefficientTerm1478*coefficientTerm3128;
coefficientTerm3131=coefficientTerm1478*coefficientTerm3129;
coefficientTerm3132=coefficientTerm1526*coefficientTerm3128;
coefficientTerm3133=coefficientTerm1526*coefficientTerm3129;
coefficientTerm3134=coefficientTerm3130+coefficientTerm3133;
coefficientTerm3135=coefficientTerm1486*coefficientTerm3128;
coefficientTerm3136=coefficientTerm1486*coefficientTerm3129;
coefficientTerm3137=coefficientTerm1527*coefficientTerm3128;
coefficientTerm3138=coefficientTerm1527*coefficientTerm3129;
coefficientTerm3139=coefficientTerm3135+coefficientTerm3138;
coefficientTerm3145=coefficientTerm3105+coefficientTerm3134;
coefficientTerm3146=coefficientTerm3108+coefficientTerm3131;
coefficientTerm3147=coefficientTerm3107+coefficientTerm3132;
coefficientTerm3148=coefficientTerm3113+coefficientTerm3139;
coefficientTerm3149=coefficientTerm3116+coefficientTerm3136;
coefficientTerm3150=coefficientTerm3115+coefficientTerm3137;
coefficientTerm3154=coefficientTerm1628*coefficientTerm2219;
coefficientTerm3155=coefficientTerm1628*coefficientTerm2220;
coefficientTerm3156=coefficientTerm1745*coefficientTerm2219;
coefficientTerm3157=coefficientTerm1745*coefficientTerm2220;
coefficientTerm3158=coefficientTerm3154+coefficientTerm3157;
coefficientTerm3159=coefficientTerm1746*coefficientTerm2219;
coefficientTerm3160=coefficientTerm1746*coefficientTerm2220;
coefficientTerm3161=coefficientTerm3156+coefficientTerm3160;
coefficientTerm3162=coefficientTerm1709*coefficientTerm2219;
coefficientTerm3163=coefficientTerm1709*coefficientTerm2220;
coefficientTerm3164=coefficientTerm1711*coefficientTerm2219;
coefficientTerm3165=coefficientTerm1711*coefficientTerm2220;
coefficientTerm3166=coefficientTerm1636*coefficientTerm2219;
coefficientTerm3167=coefficientTerm1636*coefficientTerm2220;
coefficientTerm3168=coefficientTerm1747*coefficientTerm2219;
coefficientTerm3169=coefficientTerm1747*coefficientTerm2220;
coefficientTerm3170=coefficientTerm3166+coefficientTerm3169;
coefficientTerm3171=coefficientTerm1748*coefficientTerm2219;
coefficientTerm3172=coefficientTerm1748*coefficientTerm2220;
coefficientTerm3173=coefficientTerm3168+coefficientTerm3172;
coefficientTerm3174=coefficientTerm1725*coefficientTerm2219;
coefficientTerm3175=coefficientTerm1725*coefficientTerm2220;
coefficientTerm3176=coefficientTerm1727*coefficientTerm2219;
coefficientTerm3177=coefficientTerm1727*coefficientTerm2220;
coefficientTerm3190=coefficientTerm3145+coefficientTerm3158;
coefficientTerm3191=coefficientTerm3146+coefficientTerm3155;
coefficientTerm3192=coefficientTerm3147+coefficientTerm3161;
coefficientTerm3193=coefficientTerm3111+coefficientTerm3159;
coefficientTerm3194=coefficientTerm3109+coefficientTerm3162;
coefficientTerm3195=coefficientTerm3104+coefficientTerm3163;
coefficientTerm3196=coefficientTerm3110+coefficientTerm3164;
coefficientTerm3197=coefficientTerm3106+coefficientTerm3165;
coefficientTerm3198=coefficientTerm3148+coefficientTerm3170;
coefficientTerm3199=coefficientTerm3149+coefficientTerm3167;
coefficientTerm3200=coefficientTerm3150+coefficientTerm3173;
coefficientTerm3201=coefficientTerm3119+coefficientTerm3171;
coefficientTerm3202=coefficientTerm3117+coefficientTerm3174;
coefficientTerm3203=coefficientTerm3112+coefficientTerm3175;
coefficientTerm3204=coefficientTerm3118+coefficientTerm3176;
coefficientTerm3205=coefficientTerm3114+coefficientTerm3177;
coefficientTerm3214=rotation11*rotation11;
coefficientTerm3215=rotation21*rotation21;
coefficientTerm3216=coefficientTerm3214+coefficientTerm3215;
coefficientTerm3217=coefficientTerm0300*rotation11;
coefficientTerm3218=coefficientTerm0291*rotation21;
coefficientTerm3219=coefficientTerm3218*(-1);
coefficientTerm3220=coefficientTerm3217+coefficientTerm3219;
coefficientTerm3221=coefficientTerm3220/coefficientTerm3216;
coefficientTerm3222=coefficientTerm0337*rotation11;
coefficientTerm3223=coefficientTerm0397*rotation11;
coefficientTerm3224=coefficientTerm0339*rotation11;
coefficientTerm3225=coefficientTerm0322*rotation21;
coefficientTerm3226=coefficientTerm0394*rotation21;
coefficientTerm3227=coefficientTerm0324*rotation21;
coefficientTerm3228=coefficientTerm3225*(-1);
coefficientTerm3229=coefficientTerm3226*(-1);
coefficientTerm3230=coefficientTerm3227*(-1);
coefficientTerm3231=coefficientTerm3222+coefficientTerm3228;
coefficientTerm3232=coefficientTerm3223+coefficientTerm3229;
coefficientTerm3233=coefficientTerm3224+coefficientTerm3230;
coefficientTerm3234=coefficientTerm3231/coefficientTerm3216;
coefficientTerm3235=coefficientTerm3232/coefficientTerm3216;
coefficientTerm3236=coefficientTerm3233/coefficientTerm3216;
coefficientTerm3237=coefficientTerm3220*2;
coefficientTerm3238=coefficientTerm0291*rotation11;
coefficientTerm3239=coefficientTerm0300*rotation21;
coefficientTerm3240=coefficientTerm3238+coefficientTerm3239;
coefficientTerm3241=coefficientTerm3237*coefficientTerm3240;
coefficientTerm3242=coefficientTerm3216*coefficientTerm3216;
coefficientTerm3243=coefficientTerm3241/coefficientTerm3242;
coefficientTerm3244=coefficientTerm3243*(-1);
coefficientTerm3245=coefficientTerm3235+coefficientTerm3244;
coefficientTerm3246=verticalReferenceConstant*(-1);
coefficientTerm3247=coefficientTerm2228+coefficientTerm3246;
coefficientTerm3248=horizontalGain1*loadPositionX;
coefficientTerm3249=horizontalGain2*loadVelocityX;
coefficientTerm3250=coefficientTerm3248+coefficientTerm3249;
coefficientTerm3251=coefficientTerm2221*horizontalGain3;
coefficientTerm3252=coefficientTerm2222*horizontalGain3;
coefficientTerm3253=coefficientTerm3250+coefficientTerm3252;
coefficientTerm3254=coefficientTerm2271*horizontalGain4;
coefficientTerm3255=coefficientTerm2272*horizontalGain4;
coefficientTerm3256=coefficientTerm3251+coefficientTerm3254;
coefficientTerm3257=coefficientTerm3253+coefficientTerm3255;
coefficientTerm3258=coefficientTerm2358*horizontalGain5;
coefficientTerm3259=coefficientTerm2402*horizontalGain5;
coefficientTerm3260=coefficientTerm2360*horizontalGain5;
coefficientTerm3261=coefficientTerm2404*horizontalGain5;
coefficientTerm3262=coefficientTerm2403*horizontalGain5;
coefficientTerm3263=coefficientTerm3256+coefficientTerm3259;
coefficientTerm3264=coefficientTerm3257+coefficientTerm3262;
coefficientTerm3265=coefficientTerm2597*horizontalGain6;
coefficientTerm3266=coefficientTerm2651*horizontalGain6;
coefficientTerm3267=coefficientTerm2559*horizontalGain6;
coefficientTerm3268=coefficientTerm2595*horizontalGain6;
coefficientTerm3269=coefficientTerm2653*horizontalGain6;
coefficientTerm3270=coefficientTerm2652*horizontalGain6;
coefficientTerm3271=coefficientTerm3260+coefficientTerm3265;
coefficientTerm3272=coefficientTerm3263+coefficientTerm3266;
coefficientTerm3273=coefficientTerm3258+coefficientTerm3268;
coefficientTerm3274=coefficientTerm3261+coefficientTerm3269;
coefficientTerm3275=coefficientTerm3264+coefficientTerm3270;
coefficientTerm3276=coefficientTerm3191+coefficientTerm3275;
coefficientTerm3277=coefficientTerm3190+coefficientTerm3272;
coefficientTerm3278=coefficientTerm3195+coefficientTerm3273;
coefficientTerm3279=coefficientTerm3197+coefficientTerm3271;
coefficientTerm3280=coefficientTerm3192+coefficientTerm3274;
coefficientTerm3281=coefficientTerm3047+coefficientTerm3267;
coefficientTerm3282=horizontalXReferenceConstant*(-1);
coefficientTerm3283=coefficientTerm3276+coefficientTerm3282;
coefficientTerm3284=horizontalGain1*loadPositionY;
coefficientTerm3285=horizontalGain2*loadVelocityY;
coefficientTerm3286=coefficientTerm3284+coefficientTerm3285;
coefficientTerm3287=coefficientTerm2223*horizontalGain3;
coefficientTerm3288=coefficientTerm2224*horizontalGain3;
coefficientTerm3289=coefficientTerm3286+coefficientTerm3288;
coefficientTerm3290=coefficientTerm2273*horizontalGain4;
coefficientTerm3291=coefficientTerm2274*horizontalGain4;
coefficientTerm3292=coefficientTerm3287+coefficientTerm3290;
coefficientTerm3293=coefficientTerm3289+coefficientTerm3291;
end

function [coefficientTerm3313,coefficientTerm3314,coefficientTerm3315,coefficientTerm3316,coefficientTerm3317,coefficientTerm3319, ...
    coefficientTerm3323]=dagBlock12(coefficientTerm2363,horizontalGain5,coefficientTerm2405,coefficientTerm2365,coefficientTerm2407,coefficientTerm2406, ...
    coefficientTerm3292,coefficientTerm3293,coefficientTerm2602,horizontalGain6,coefficientTerm2654,coefficientTerm2565, ...
    coefficientTerm2600,coefficientTerm2656,coefficientTerm2655,coefficientTerm3199,coefficientTerm3198,coefficientTerm3203, ...
    coefficientTerm3205,coefficientTerm3200,coefficientTerm3053,horizontalYReferenceConstant,coefficientTerm3221,yawRateGain, ...
    coefficientTerm3245,yawReferenceConstant)
coefficientTerm3294=coefficientTerm2363*horizontalGain5;
coefficientTerm3295=coefficientTerm2405*horizontalGain5;
coefficientTerm3296=coefficientTerm2365*horizontalGain5;
coefficientTerm3297=coefficientTerm2407*horizontalGain5;
coefficientTerm3298=coefficientTerm2406*horizontalGain5;
coefficientTerm3299=coefficientTerm3292+coefficientTerm3295;
coefficientTerm3300=coefficientTerm3293+coefficientTerm3298;
coefficientTerm3301=coefficientTerm2602*horizontalGain6;
coefficientTerm3302=coefficientTerm2654*horizontalGain6;
coefficientTerm3303=coefficientTerm2565*horizontalGain6;
coefficientTerm3304=coefficientTerm2600*horizontalGain6;
coefficientTerm3305=coefficientTerm2656*horizontalGain6;
coefficientTerm3306=coefficientTerm2655*horizontalGain6;
coefficientTerm3307=coefficientTerm3296+coefficientTerm3301;
coefficientTerm3308=coefficientTerm3299+coefficientTerm3302;
coefficientTerm3309=coefficientTerm3294+coefficientTerm3304;
coefficientTerm3310=coefficientTerm3297+coefficientTerm3305;
coefficientTerm3311=coefficientTerm3300+coefficientTerm3306;
coefficientTerm3312=coefficientTerm3199+coefficientTerm3311;
coefficientTerm3313=coefficientTerm3198+coefficientTerm3308;
coefficientTerm3314=coefficientTerm3203+coefficientTerm3309;
coefficientTerm3315=coefficientTerm3205+coefficientTerm3307;
coefficientTerm3316=coefficientTerm3200+coefficientTerm3310;
coefficientTerm3317=coefficientTerm3053+coefficientTerm3303;
coefficientTerm3318=horizontalYReferenceConstant*(-1);
coefficientTerm3319=coefficientTerm3312+coefficientTerm3318;
coefficientTerm3320=coefficientTerm3221*yawRateGain;
coefficientTerm3321=coefficientTerm3245+coefficientTerm3320;
coefficientTerm3322=yawReferenceConstant*(-1);
coefficientTerm3323=coefficientTerm3321+coefficientTerm3322;
end
