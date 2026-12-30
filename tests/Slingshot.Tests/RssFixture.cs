using System;
using Slingshot.Core;

namespace Slingshot.Tests
{
    /// <summary>Real Solar System bodies, copied from GameData/RealSolarSystem/RSSKopernicus/*.cfg.</summary>
    public static class RssFixture
    {
        public const double Epoch = -31542641.784; // RSSKopernicusSettings.cfg
        public static readonly DateTime GameStart = new DateTime(1951, 1, 1, 0, 0, 0, DateTimeKind.Utc);

        public static double UT(int y, int m, int d) => (new DateTime(y, m, d, 0, 0, 0, DateTimeKind.Utc) - GameStart).TotalSeconds;
        public static DateTime Date(double ut) => GameStart.AddSeconds(ut);

        public static Ephemeris Build()
        {
            var eph = new Ephemeris();
            const double muSun = 1.3271244004193938e20;
            int sun = eph.Add(new BodyData { Name = "Sun", Mu = muSun, Radius = 696342000 });

            int Planet(string name, double mu, double radius, double atm, double a, double e, double inc, double mean, double lan, double argPe, int parent, double parentMu)
            {
                var b = new BodyData
                {
                    Name = name, Mu = mu, Radius = radius, AtmosphereDepth = atm, ParentIndex = parent,
                    Orbit = new KeplerElements(a, e, Deg(inc), Deg(lan), Deg(argPe), Deg(mean), Epoch, parentMu),
                    Soi = Ephemeris.LaplaceSoi(a, mu, parentMu)
                };
                return eph.Add(b);
            }

            Planet("Mercury", 2.2031780000000021e13, 2439700, 0, 57908973645.88802, 0.2056187266319207, 28.60252108855048, 318.2162077814089, 10.86541167564728, 66.90371044151551, sun, muSun);
            Planet("Venus", 3.2485859200000006e14, 6049000, 145000, 108209548790.4671, 0.006810339650842032, 24.46397633556437, 311.2459947553124, 7.981603378781639, 123.7121294282329, sun, muSun);
            int earth = Planet("Earth", 3.9860043543609598e14, 6371000, 140000, 149598261150.4425, 0.01609636160505683, 23.44603795469773, 357.0607464120944, 359.9965004168758, 102.9720683296131, sun, muSun);
            Planet("Mars", 4.282837362069909e13, 3375800, 125000, 227949699961.9763, 0.09326110278323557, 24.69272426910055, 169.3913127942378, 3.351911063089117, 332.1022655295414, sun, muSun);
            int jup = Planet("Jupiter", 1.266865349218008e17, 69373000, 1550000, 778188938659.7554, 0.04872660654702194, 23.25313306947884, 302.5812396096649, 3.262077289923354, 10.75642751202877, sun, muSun);
            int sat = Planet("Saturn", 3.793120749865224e16, 57216000, 2000000, 1424838758613.269, 0.05347166506749872, 22.56992281132335, 67.46885226487360, 5.970845343832233, 85.04661202834268, sun, muSun);
            Planet("Uranus", 5.793951322279009e15, 24702000, 1400000, 2866832853163.975, 0.04620653158718433, 23.67256993343676, 286.8267359944493, 1.846089669223938, 169.6876790522249, sun, muSun);
            int nep = Planet("Neptune", 6.835099502439672e15, 24085000, 1250000, 4497455832811.736, 0.008090397688364061, 22.30735942964904, 162.0995481888285, 3.512610711801178, 29.81485402991322, sun, muSun);
            Planet("Moon", 4.9028000661637961e12, 1737100, 0, 384308437.7707066, 0.05328149353682574, 28.36267790798491, 222.7012350930954, 2.296616161126016, 199.7640930160823, earth, 3.9860043543609598e14);
            const double muJ = 1.266865349218008e17, muS = 3.793120749865224e16, muN = 6.835099502439672e15;
            Planet("Io", 5.959916033410404e12, 1811300, 0, 422018294.5236953, 0.003545858426216978, 25.46409538664874, 195.3274089855250, 358.0466431678460, 231.2703460977786, jup, muJ);
            Planet("Europa", 3.202738774922892e12, 1550800, 0, 671253637.5417169, 0.009511727119926178, 25.70364276471991, 276.2652038284650, 358.9360081847504, 53.13210737539627, jup, muJ);
            Planet("Ganymede", 9.887834453334144e12, 2624100, 0, 1070823468.894524, 0.001190086418361844, 25.27071366962049, 232.6753228788302, 358.0125219248113, 139.2992571342065, jup, muJ);
            Planet("Callisto", 7.179289361397270e12, 2409300, 0, 1883812366.573522, 0.007973319796896609, 25.44080019822134, 15.81614025483249, 358.5022563372704, 320.7359683492656, jup, muJ);
            Planet("Titan", 8.978138376543e12, 2573300, 600000, 1221966238.511425, 0.02891936561555365, 6.460492679775526, 75.16117358815676, 126.4945233702913, 182.0886765021483, sat, muS);
            Planet("Triton", 1.427598140725034e12, 1353400, 0, 354767243.5406647, 0.0001688014359763687, 156.834, 358.6561877626771, 197.1953239788069, 220.4523286895169, nep, muN);
            eph.Finish();
            return eph;
        }

        public static double Deg(double d) => d * Math.PI / 180.0;
    }
}
