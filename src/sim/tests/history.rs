    /// T-130C：`record_birth` 的 `entrance_t = None` 只建「曾出现」条目，不写边进入时刻、
    /// 不记 `timeEntranceVehicleCount`；`Some(t)` 才写 entrance_t 并让同桶计数 +1（再投同桶 ⇒ 2）。
    #[test]
    fn history_record_birth_entrance_count_only_with_timestamp() {
        let mut sim = Simulator::new(Network::default(), 0.1);
        sim.record_birth("ext", 1, None);
        assert!(sim.veh_stats.contains_key("ext"), "曾出现条目出生即建");
        assert!(sim.veh_stats["ext"].edges.is_empty(), "无 entrance_t 不建边字段");
        assert!(sim.time_entrance_vehicle_count(1).is_empty(), "无 entrance_t 不记入场计数");

        sim.record_birth("nat", 1, Some(0.2));
        assert_eq!(sim.veh_stats["nat"].edges[&1].entrance_t, Some(0.2));
        let bucket = Simulator::time_bucket(0.2);
        assert_eq!(sim.time_entrance_vehicle_count(1).get(&bucket), Some(&1));
        sim.record_birth("nat2", 1, Some(0.2));
        assert_eq!(sim.time_entrance_vehicle_count(1).get(&bucket), Some(&2), "同桶逐次 +1");
    }

    /// T-130C：`record_vehicle_samples` 只遍历显式 id 切片（不在切片内的车不产生本步样本）。
    #[test]
    fn history_record_vehicle_samples_use_explicit_ids_slice() {
        let mut sim = Simulator::new(straight_net(1, 300.0, 2, 0.0), 0.1);
        sim.insert_external_vehicle(
            "a",
            &VehicleParams::default(),
            Landing::on_road(1, 1, 10.0),
        );
        sim.insert_external_vehicle(
            "b",
            &VehicleParams::default(),
            Landing::on_road(1, 1, 20.0),
        );
        sim.record_vehicle_samples(&["a".to_string()]);
        assert_eq!(sim.veh_stats["a"].edges[&1].speed_n, 1, "切片内 a 记一次样本");
        assert!(
            sim.veh_stats["b"].edges.is_empty(),
            "切片外的 b 不得被全表扫描计样本"
        );
    }
