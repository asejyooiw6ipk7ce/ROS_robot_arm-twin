using System;
using System.Collections.Generic;
using System.IO;
using UnityEngine;

namespace RobotTwin.Infra
{
    [Serializable]
    public class SavedPoint
    {
        public int No;
        public double J1, J2, J3, J4, J5, J6;
    }

    [Serializable]
    class PointFile
    {
        public List<SavedPoint> Points = new List<SavedPoint>();
    }

    // 저장한 점(번호 + 관절값)을 파일에 보관. 드라이버를 재시작해도 복원할 수 있게 한다.
    public static class PointStore
    {
        static string FilePath => Path.Combine(Application.dataPath, "..", "data","points.json");
        public static List<SavedPoint> Load()
        {
            if(!File.Exists(FilePath)) return new List<SavedPoint>();
            var file = JsonUtility.FromJson<PointFile>(File.ReadAllText(FilePath));
            return file?.Points ?? new List<SavedPoint>();
        }

        // 같은 번호가 있으면 덮어쓰고, 없으면 추가
        public static void Upsert(SavedPoint p)
        {
            var points = Load();
            int i = points.FindIndex(x => x.No == p.No);
            if (i >= 0) points[i] = p; else points.Add(p);

            Directory.CreateDirectory(Path.GetDirectoryName(FilePath));
            File.WriteAllText(FilePath, JsonUtility.ToJson(new PointFile { Points = points }, true));
        }

    }
}