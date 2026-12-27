静的障害物の包含球単位観測。Simと同じ階層にOBSTACLE_SENSORフォルダを配置。
既存の検索パスを利用。BUILD_OBSTACLE_SENSOR_MEX を実行してから TEST_OBSTACLE_SENSOR を実行。
MEXがなければMATLAB全走査。観測半径8mは仮値。安全保証ではない。
結果 obstacleSphereIDs は logger.Data.Obstacles.Spheres の行番号（1始まり）。
実MEXおよびGUIの実行は未検証。Python比較はLinuxのC++共有ライブラリで同じBVHコアを使用し、MEX呼び出し時間は含まない。
