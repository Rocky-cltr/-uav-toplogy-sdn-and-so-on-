#include "ns3/core-module.h"
#include <mlpack/core.hpp>
#include <mlpack/methods/kmeans/kmeans.hpp>
#include <armadillo>
using namespace ns3;
using namespace mlpack;  // Use the mlpack namespace directly

void PerformKMeans()
{
    // Generate some sample data (100 points in 2 dimensions)
    arma::mat data = arma::randu<arma::mat>(2, 100);

    // Set the number of clusters
    size_t clusters = 3;

    // Perform K-Means clustering
    arma::Row<size_t> assignments;
    arma::mat centroids;

    // Use the KMeans class directly from the mlpack namespace
    KMeans<> kmeans;
    kmeans.Cluster(data, clusters, assignments, centroids);

    // Output the cluster centroids
    std::cout << "Cluster centroids:\n" << centroids << std::endl;
}

int main(int argc, char *argv[])
{
    CommandLine cmd;
    cmd.Parse(argc, argv);

    // Schedule the K-Means function
    Simulator::Schedule(Seconds(1.0), &PerformKMeans);

    // Run the simulation
    Simulator::Run();
    Simulator::Destroy();

    return 0;
}
